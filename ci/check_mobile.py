"""Check detector pose scale and dynamic TF across synthetic map replacements."""

from contextlib import ExitStack
import math
import socket
import sys

from clover_msgs.msg import Marker, MarkerArray
from clover_msgs.srv import SetMarkers
import cv2
import numpy as np
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from tf2_msgs.msg import TFMessage

sys.path.insert(0, "/src/ws/src/clover_bringup/tests")
from check_graph import component_container, spin_for, spin_until


CAMERA = "synthetic_optical"
WIDTH, HEIGHT, SIDE, FOCAL = 800, 240, 96, 600.0
LEFT, REMOVED, RESIZED, EXPLICIT, OUTSIDE = 151, 159, 163, 167, 238
CENTERS = dict(zip((LEFT, REMOVED, RESIZED, EXPLICIT, OUTSIDE), (96, 248, 400, 552, 704)))
DEFAULT, OVERRIDE = 0.16, 0.24
FIRST = {LEFT: 0.20, REMOVED: 0.28, RESIZED: 0.12, EXPLICIT: 0.14}
SPARSE = {LEFT: 0.20, RESIZED: 0.26}


def render(shift):
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_250)
    pixels = np.full((HEIGHT, WIDTH), 255, np.uint8)
    top = (HEIGHT - SIDE) // 2
    for marker_id, center in CENTERS.items():
        left = center + shift - SIDE // 2
        pixels[top:top + SIDE, left:left + SIDE] = cv2.aruco.drawMarker(dictionary, marker_id, SIDE)
    return Image(width=WIDTH, height=HEIGHT, encoding="mono8", step=WIDTH, data=pixels.tobytes())


def check_pose(marker, tf, length, shift):
    assert math.isclose(marker.length, length, abs_tol=1e-6), (marker.id, marker.length, length)
    x = CENTERS[marker.id] + shift - WIDTH / 2
    expected = np.array([x, 0.0, FOCAL]) * length / SIDE
    p = marker.pose.position
    np.testing.assert_allclose([p.x, p.y, p.z], expected, rtol=0.02, atol=0.003)
    if tf is not None:
        t = tf.translation
        np.testing.assert_allclose([t.x, t.y, t.z], [p.x, p.y, p.z], atol=1e-7)
        assert tf.rotation == marker.pose.orientation


def check_mobile(node):
    sensor = qos_profile_sensor_data
    retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    maps = node.create_publisher(MarkerArray, "/mobile_test/map", retained)
    images = node.create_publisher(Image, "/mobile_test/image", sensor)
    calibration = node.create_publisher(CameraInfo, "/mobile_test/info", sensor)
    override = node.create_client(SetMarkers, "/aruco_detect/set_length_override")
    detections, transforms = {}, {}

    def collect_tf(message):
        for tf in message.transforms:
            if tf.header.frame_id == CAMERA:
                transforms.setdefault(tf.header.stamp.sec, []).append(tf)

    node.create_subscription(TFMessage, "/tf", collect_tf, 10)
    node.create_subscription(MarkerArray, "/mobile_test/markers",
                             lambda msg: detections.update({msg.header.stamp.sec: msg}), sensor)
    assert override.wait_for_service(timeout_sec=5.0), "Length override service unavailable"
    spin_until(node, lambda: all(pub.get_subscription_count() for pub in (images, calibration, maps))
               and node.count_publishers("/mobile_test/markers") and node.count_publishers("/tf"),
               "Missing synthetic detector endpoints")
    info = CameraInfo(width=WIDTH, height=HEIGHT, distortion_model="plumb_bob")
    info.header.frame_id = CAMERA
    info.k = [FOCAL, 0., (WIDTH - 1) / 2, 0., FOCAL, (HEIGHT - 1) / 2, 0., 0., 1.]
    info.d = [0.] * 5

    def replace_map(lengths):
        snapshot = MarkerArray()
        snapshot.header.frame_id = "synthetic_board"
        snapshot.markers = [Marker(id=i, length=value) for i, value in lengths.items()]
        maps.publish(snapshot)
        spin_for(node, 0.1)

    def observe(lengths, shift=0, explicit=False):
        image = render(shift)
        expected_tf = {f"aruco_{i}" for i in CENTERS if i not in lengths}
        # A map update and an image travel on different topics. Confirm membership
        # by the TF batch for this capture before diagnosing any length error.
        for _ in range(5):
            info.header.stamp.sec += 1
            seq = info.header.stamp.sec
            image.header = info.header
            calibration.publish(info)
            spin_for(node, 0.03)
            images.publish(image)
            spin_until(node, lambda: seq in detections and seq in transforms,
                       "Missing matched detection and dynamic TF")
            observed = detections[seq]
            assert observed.header == image.header
            assert sorted(m.id for m in observed.markers) == sorted(CENTERS)
            assert all(t.header == image.header for t in transforms[seq])
            if sorted(t.child_frame_id for t in transforms[seq]) == sorted(expected_tf):
                break
        else:
            raise AssertionError("Dynamic TF children do not match the sparse map")

        children = {t.child_frame_id: t.transform for t in transforms[seq]}
        markers = {m.id: m for m in observed.markers}
        if REMOVED not in lengths and math.isclose(markers[REMOVED].length, FIRST[REMOVED], abs_tol=1e-6):
            check_pose(markers[REMOVED], children[f"aruco_{REMOVED}"], FIRST[REMOVED], shift)
            raise AssertionError("Removed marker retained old map length")
        for i, marker in markers.items():
            length = OVERRIDE if explicit and i == EXPLICIT else lengths.get(i, DEFAULT)
            check_pose(marker, children.get(f"aruco_{i}"), length, shift)

    replace_map(FIRST)
    observe(FIRST)
    future = override.call_async(SetMarkers.Request(markers=[Marker(id=EXPLICIT, length=OVERRIDE)]))
    spin_until(node, future.done, "Length override timed out")
    assert future.result().success, "Synthetic length override rejected"
    observe(FIRST, explicit=True)
    replace_map(SPARSE)
    observe(SPARSE, explicit=True)
    observe(SPARSE, shift=16, explicit=True)
    # A formerly removed ID can rejoin with a new size. Service overrides still win.
    restored = {**FIRST, REMOVED: 0.10, EXPLICIT: 0.30}
    replace_map(restored)
    observe(restored, explicit=True)


def main():
    if not __debug__ or {name for _, name in socket.if_nameindex()} != {"lo"}:
        raise RuntimeError("Run with assertions enabled in a loopback-only network namespace")
    rclpy.init(args=[])
    with ExitStack() as cleanup:
        cleanup.callback(rclpy.try_shutdown)
        node = rclpy.create_node("clover_mobile_test")
        cleanup.callback(node.destroy_node)
        load = component_container(node, cleanup, "test_mobile")
        load("aruco_pose", "ArucoDetectNode", {
            "image_topic": "/mobile_test/image", "camera_info_topic": "/mobile_test/info",
            "dictionary": 2, "length": DEFAULT, "max_fps": 0.0,
            "use_map_markers": True, "estimate_map_marker_poses": True,
            "send_tf": True, "estimate_poses": True, "known_vertical": "",
        }, intra_process=True, remaps=["/aruco_map/map:=/mobile_test/map",
                                      "/aruco_detect/markers:=/mobile_test/markers"])
        check_mobile(node)


if __name__ == "__main__":
    main()
