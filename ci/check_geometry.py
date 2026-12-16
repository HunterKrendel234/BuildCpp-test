"""Exercise conflicting IDs, tilt and IMU timing on an isolated synthetic map."""

from contextlib import ExitStack
import math
from pathlib import Path
import socket
import sys
from tempfile import TemporaryDirectory

from clover_msgs.msg import Marker, MarkerArray
import cv2
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Imu
from tf2_msgs.msg import TFMessage
from tf2_ros import StaticTransformBroadcaster

sys.path.insert(0, "/src/ws/src/clover_bringup/tests")
from check_graph import component_container, spin_for, spin_until


CAMERA = "synthetic_optical"
BOARD = "synthetic_board"
VERTICAL = "synthetic_vertical"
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


def check_tilt(node, info, send, poses, transforms):
    # PnP returns Rx(pi). Relative to it, Ry(pi/4) Rx(-pi/4) has zero yaw,
    # so the known vertical determines the complete corrected orientation.
    r = math.sqrt(0.5)
    rotation = np.array([[r, -0.5, 0.5], [0., -r, -r], [r, 0.5, -0.5]])
    vertical = TransformStamped()
    vertical.header.frame_id = CAMERA
    vertical.child_frame_id = VERTICAL
    q = vertical.transform.rotation
    q.x, q.y, q.z, q.w = (1 + r) / 2, (r - 1) / 2, r / 2, r / 2
    broadcaster = StaticTransformBroadcaster(node)
    spin_until(node, lambda: node.count_subscribers("/tf_static"), "Missing static TF listener")
    broadcaster.sendTransform(vertical)
    spin_for(node, 0.2)
    intrinsics = K.copy()
    intrinsics[0, 0] = intrinsics[1, 1] = 192.
    info.k = intrinsics.ravel().tolist()

    def frame(seq, ids, depth, bad):
        points = np.vstack([corners(i) for i in ids])
        center = points.mean(axis=0)
        centered = points - center
        image = (centered[:, :2] * [192 / depth, -192 / depth] + intrinsics[:2, 2]).astype(np.float32)
        assert np.all(image > 0) and np.all(image < [info.width, info.height])
        ok, rv, tv = cv2.solvePnP(centered, image, intrinsics, D, flags=cv2.SOLVEPNP_ITERATIVE)
        assert ok
        np.testing.assert_allclose(cv2.Rodrigues(rv)[0], np.diag([1., -1., -1.]), atol=1e-5)
        np.testing.assert_allclose(tv.ravel(), [0., 0., depth], atol=1e-5)
        # All marker centers remain in front. Only one observed corner crosses
        # the camera plane in each bad frame, and only after tilt correction.
        z = depth + centered @ rotation[2]
        assert np.all(z.reshape(-1, 4).mean(axis=1) > 0)
        assert np.count_nonzero(z <= 0) == int(bad)
        by_id = dict(zip(ids, image.reshape(-1, 4, 2)))
        send(seq, ids, by_id.__getitem__)
        if bad:
            spin_for(node, 0.15)
            return
        spin_until(node, lambda: seq in poses and seq in transforms, f"Missing good tilted frame {seq}")
        pose, tf = poses[seq], transforms[seq]
        origin = np.array([0., 0., depth]) - rotation @ center
        for pos, rot in ((pose.position, pose.orientation), (tf.translation, tf.rotation)):
            np.testing.assert_allclose([pos.x, pos.y, pos.z], origin, atol=1e-4)
            # Compare equivalent quaternion signs and confirm TF actually took effect.
            actual = np.array([rot.x, rot.y, rot.z, rot.w])
            np.testing.assert_allclose(actual if rot.w >= 0 else -actual, [q.x, q.y, q.z, q.w], atol=1e-4)

    rejected = set()
    # In the valid single-marker case the map origin itself is behind the
    # camera. The check must apply to observed corners, not the whole board.
    for start, ids, near in ((20, (142,), 0.125), (30, VISIBLE, 0.375)):
        frame(start, ids, 2 * near, False)
        for seq in range(start + 1, start + 4):
            rejected.add(seq)
            frame(seq, ids, near, True)
        frame(start + 4, ids, 2 * near, False)
    spin_for(node, 0.2)
    assert rejected.isdisjoint(poses) and rejected.isdisjoint(transforms), (
        "Published a corner behind the camera after tilt correction "
        f"(pose {sorted(rejected.intersection(poses))}, TF {sorted(rejected.intersection(transforms))})")


def check_imu(node, send, poses, transforms):
    # No map TF exists. The only extrinsic is camera_from_body = Rx(pi).
    # With ENU_from_body = Rx(roll), the aligned result is Rx(pi - roll).
    extrinsic = TransformStamped()
    extrinsic.header.frame_id = CAMERA
    extrinsic.child_frame_id = "base_link"
    extrinsic.transform.rotation.x = 1.0
    extrinsic.transform.rotation.w = 0.0
    broadcaster = StaticTransformBroadcaster(node)
    imu = node.create_publisher(Imu, "/geometry_test/imu", qos_profile_sensor_data)
    spin_until(node, lambda: imu.get_subscription_count() and node.count_subscribers("/tf_static"),
               "Missing map IMU or static TF listener")
    broadcaster.sendTransform(extrinsic)
    spin_for(node, 0.2)

    def sample(sec, offset_ms, roll, *, valid=True):
        msg = Imu()
        msg.header.frame_id = "base_link"
        stamp = msg.header.stamp
        stamp.sec, stamp.nanosec = divmod(sec * 10**9 + offset_ms * 10**6, 10**9)
        half = math.radians(roll) / 2
        msg.orientation.x, msg.orientation.w = math.sin(half), math.cos(half)
        msg.orientation_covariance[0] = 0.001 if valid else -1.0
        imu.publish(msg)
        # Allow the depth-one reader to process each IMU before the next arrives.
        spin_for(node, 0.06)

    def frame(sec, roll):
        send(sec, VISIBLE)
        spin_until(node, lambda: sec in poses and sec in transforms, f"Missing IMU test frame {sec}")
        pose, tf = poses[sec], transforms[sec]
        rotations = []
        for pos, rot in ((pose.position, pose.orientation), (tf.translation, tf.rotation)):
            np.testing.assert_allclose([pos.x, pos.y, pos.z], [0., 0., HEIGHT], atol=1e-4)
            q = np.array([rot.x, rot.y, rot.z, rot.w])
            rotations.append(q if rot.x >= 0 else -q)
        if sec == 41 and np.allclose(rotations, [1., 0., 0., 0.], atol=1e-4):
            raise AssertionError("Delayed markers lost the capture-time IMU on both outputs")
        half = math.radians(roll) / 2
        expected = [math.cos(half), 0., 0., math.sin(half)]
        np.testing.assert_allclose(rotations, [expected, expected], atol=1e-4, err_msg=f"Frame {sec}")

    sample(40, 0, 17)
    frame(40, 17)  # Verify the extrinsic and the correction path before testing delay.
    sample(41, -15, -24)
    sample(41, 180, 32)
    frame(41, -24)

    # The nearest usable measurement can lie on either side of the capture.
    sample(42, -30, 19)
    sample(42, 8, -14)
    sample(42, 70, 31)
    frame(42, -14)
    sample(43, -5, 11)
    sample(43, 65, -19)
    frame(43, 11)
    sample(44, -101, 20)
    sample(44, 101, -15)
    frame(44, 0)  # Outside the window, retain raw PnP.
    sample(45, 100, 22)
    frame(45, 22)

    # A clock rollback invalidates a near-perfect match from the old timeline.
    sample(46, 2, 27)
    sample(46, -250, -15)
    frame(46, 0)
    sample(47, 5, -14)
    frame(47, -14)
    # Unavailable orientation also invalidates earlier samples until recovery.
    sample(48, -6, 26)
    sample(48, 1, 14, valid=False)
    frame(48, 0)
    sample(49, -4, 10)
    frame(49, 10)

    # A matching capture expires from the bounded history even when its own
    # offset is zero. Test the time limit separately from the sample count.
    sample(50, 0, 15)
    sample(50, 400, 35)
    frame(50, 15)
    sample(51, 0, 15)
    sample(51, 401, 35)
    frame(51, 0)
    sample(52, 0, 15)
    for offset in range(120, 390, 7):
        sample(52, offset, 35)
    frame(52, 0)
    sample(53, 0, -18)
    frame(53, -18)


def check_geometry(node, *, tilt=False, imu=False):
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

    def send(seq, ids, project=pixels):
        info.header.stamp.sec = seq
        calibration.publish(info)
        spin_for(node, 0.05)
        observations = MarkerArray(header=info.header)
        for marker_id in ids:
            marker = Marker(id=marker_id, length=SIDE)
            for corner, (u, v) in zip((marker.c1, marker.c2, marker.c3, marker.c4), project(marker_id)):
                corner.x, corner.y = float(u), float(v)
            observations.markers.append(marker)
        detections.publish(observations)

    if tilt:
        check_tilt(node, info, send, poses, transforms)
        return
    if imu:
        check_imu(node, send, poses, transforms)
        return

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
    if sys.argv[1:] not in ([], ["--tilt-only"], ["--imu-only"]):
        raise SystemExit("usage: check_geometry.py [--tilt-only | --imu-only]")
    imu = "--imu-only" in sys.argv
    check_fixture()
    rclpy.init(args=[])
    with ExitStack() as cleanup:
        cleanup.callback(rclpy.try_shutdown)
        node = rclpy.create_node("clover_geometry_test")
        cleanup.callback(node.destroy_node)
        board = Path(cleanup.enter_context(TemporaryDirectory())) / "synthetic.txt"
        board.write_text("".join(f"{i} {SIDE} {x} {y} 0 0 0 0\n" for i, (x, y) in CENTERS.items()))
        load = component_container(node, cleanup, "test_geometry")
        remaps = ["/aruco_map/pose:=/geometry_test/pose"]
        if imu:
            remaps.append("/mavros/imu/data:=/geometry_test/imu")
        load("aruco_pose", "ArucoMapNode", {
            "map": str(board), "frame_id": BOARD, "known_vertical": "map" if imu else VERTICAL,
            "camera_info_topic": "/geometry_test/info", "markers_topic": "/geometry_test/markers",
        }, intra_process=True, remaps=remaps)
        check_geometry(node, tilt="--tilt-only" in sys.argv, imu=imu)


if __name__ == "__main__":
    main()
