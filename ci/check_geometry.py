"""Reject a conflicting map ID without losing adjacent valid observations."""

from contextlib import ExitStack
from pathlib import Path
import socket
import sys
from tempfile import TemporaryDirectory

from clover_msgs.msg import Marker, MarkerArray
import cv2
from geometry_msgs.msg import PoseWithCovarianceStamped
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo
from tf2_msgs.msg import TFMessage

sys.path.insert(0, "/src/ws/src/clover_bringup/tests")
from check_graph import component_container, spin_for, spin_until


CAMERA = "synthetic_optical"
BOARD = "synthetic_board"
K = np.array([[640., 0., 320.], [0., 640., 240.], [0., 0., 1.]])
D = np.zeros(5)
HEIGHT, SIDE = 2., 0.25
CENTERS = {141: (-0.25, 0.25), 142: (0.25, 0.25), 143: (-0.25, -0.25),
           144: (0.25, -0.25), 210: (1.5, -0.25)}
NEAR = (141, 142, 143)
VISIBLE = (*NEAR, 144)
CONFLICT = (*NEAR, 210)


def corners(marker_id):
    x, y = CENTERS[marker_id]
    h = SIDE / 2
    return np.array([(x-h, y+h, 0), (x+h, y+h, 0), (x+h, y-h, 0), (x-h, y-h, 0)], np.float32)


def pixels(marker_id):
    # The fourth square stays fixed in the image. Only the reported ID changes.
    points = corners(144 if marker_id == 210 else marker_id)
    return points[:, :2] * [K[0, 0] / HEIGHT, -K[1, 1] / HEIGHT] + K[:2, 2]


def check_fixture():
    # Mirror the original centered PnP solve. Its success flag alone cannot reject this frame.
    objects = np.vstack([corners(i) for i in CONFLICT])
    objects -= objects.mean(axis=0)
    image = np.vstack([pixels(i) for i in CONFLICT]).astype(np.float32)
    ok, rvec, tvec = cv2.solvePnP(objects, image, K, D, flags=cv2.SOLVEPNP_ITERATIVE)
    assert ok and np.isfinite([rvec, tvec]).all() and tvec[2, 0] > 0, "Invalid regression fixture"
    projected, _ = cv2.projectPoints(objects, rvec, tvec, K, D)
    errors = np.linalg.norm(projected.reshape(-1, 2) - image, axis=1).reshape(-1, 4).mean(axis=1)
    print("Synthetic conflicting frame, mean corner errors in pixels", errors.tolist(), flush=True)
    assert max(errors) > 20, "Expected gross mismatch on at least one 80-pixel square"


def check_geometry(node):
    qos = qos_profile_sensor_data
    calibration = node.create_publisher(CameraInfo, "/geometry_test/info", qos)
    detections = node.create_publisher(MarkerArray, "/geometry_test/markers", qos)
    poses, transforms = {}, {}

    def pose_received(message):
        assert message.header.frame_id == CAMERA
        poses[message.header.stamp.sec] = message.pose.pose

    def tf_received(message):
        for item in message.transforms:
            if item.child_frame_id == BOARD and item.header.frame_id == CAMERA:
                transforms[item.header.stamp.sec] = item.transform

    node.create_subscription(PoseWithCovarianceStamped, "/geometry_test/pose", pose_received, qos)
    node.create_subscription(TFMessage, "/tf", tf_received, 10)
    spin_until(node, lambda: calibration.get_subscription_count() and detections.get_subscription_count()
               and node.count_publishers("/geometry_test/pose") and node.count_publishers("/tf"),
               "Synthetic map pipeline did not match")
    info = CameraInfo(width=640, height=480, distortion_model="plumb_bob")
    info.header.frame_id = CAMERA
    info.k = K.ravel().tolist()
    info.d = D.tolist()

    def send(seq, ids):
        info.header.stamp.sec = seq
        calibration.publish(info)
        spin_for(node, 0.05)
        observations = MarkerArray(header=info.header)
        for marker_id in ids:
            marker = Marker(id=marker_id, length=SIDE)
            for corner, (u, v) in zip((marker.c1, marker.c2, marker.c3, marker.c4), pixels(marker_id)):
                corner.x, corner.y = float(u), float(v)
            observations.markers.append(marker)
        detections.publish(observations)

    def valid(seq, ids):
        send(seq, ids)
        spin_until(node, lambda: seq in poses and seq in transforms, f"Missing good frame {seq}")
        pose, tf = poses[seq], transforms[seq]
        for pos, rot in ((pose.position, pose.orientation), (tf.translation, tf.rotation)):
            np.testing.assert_allclose([pos.x, pos.y, pos.z], [0, 0, HEIGHT], atol=1e-4)
            np.testing.assert_allclose([abs(rot.x), rot.y, rot.z, rot.w], [1, 0, 0, 0], atol=1e-4)

    valid(10, NEAR)
    valid(11, VISIBLE)
    # Repeated, independently stamped inputs avoid mistaking one best-effort drop for rejection.
    rejected = {12, 13, 14}
    for seq in sorted(rejected):
        send(seq, CONFLICT)
        spin_for(node, 0.15)
    valid(15, VISIBLE)
    valid(16, NEAR)
    valid(17, (141,))
    spin_for(node, 0.2)
    assert rejected.isdisjoint(poses) and rejected.isdisjoint(transforms), (
        "Published a contradictory map frame", sorted(rejected.intersection(poses)),
        sorted(rejected.intersection(transforms)))


def main():
    if not __debug__ or {name for _, name in socket.if_nameindex()} != {"lo"}:
        raise RuntimeError("Run with assertions enabled in a loopback-only network namespace")
    check_fixture()
    rclpy.init(args=[])
    with ExitStack() as cleanup:
        cleanup.callback(rclpy.try_shutdown)
        node = rclpy.create_node("clover_geometry_test")
        cleanup.callback(node.destroy_node)
        board = Path(cleanup.enter_context(TemporaryDirectory())) / "synthetic.txt"
        board.write_text("".join(f"{i} {SIDE} {x} {y} 0 0 0 0\n" for i, (x, y) in CENTERS.items()))
        load = component_container(node, cleanup, "test_geometry")
        load("aruco_pose", "ArucoMapNode", {
            "map": str(board), "frame_id": BOARD, "known_vertical": "synthetic_vertical",
            "camera_info_topic": "/geometry_test/info", "markers_topic": "/geometry_test/markers",
        }, intra_process=True, remaps=["/aruco_map/pose:=/geometry_test/pose"])
        check_geometry(node)


if __name__ == "__main__":
    main()
