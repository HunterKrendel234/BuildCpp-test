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
           144: (0.25, -0.25), 210: (1.5, -0.25),
           145: (-0.75, 0.), 146: (0.75, 0.), 147: (0., 0.16), 148: (0., -0.16)}
NEAR = (141, 142, 143)
VISIBLE = (*NEAR, 144)
CONFLICT = (*NEAR, 210)
EXTERNAL = (204, 301)  # Absent from the map, respectively inside and outside the dictionary.


def corners(marker_id):
    x, y = CENTERS[marker_id]
    h = SIDE / 2
    return np.array([(x-h, y+h, 0), (x+h, y+h, 0), (x+h, y-h, 0), (x-h, y-h, 0)], np.float32)


def pixels(marker_id):
    # The fourth square stays fixed in the image. Only the reported ID changes.
    points = corners(144 if marker_id == 210 or marker_id in EXTERNAL else marker_id)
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


def check_imu(node, send, poses, transforms, *, single=False):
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

    if single:
        rejected = set()

        def absent(sec, ids):
            rejected.add(sec)
            send(sec, ids)
            spin_for(node, 0.15)
            if sec in poses or sec in transforms:
                raise AssertionError("Single-marker map published without a usable vertical")

        def restored(sec, ids):
            send(sec, ids)
            spin_until(node, lambda: sec in poses and sec in transforms, "Map did not recover")
            for value in (poses[sec].position, transforms[sec].translation):
                np.testing.assert_allclose([value.x, value.y, value.z], [0., 0., HEIGHT], atol=1e-4)

        # A known square plus an independently tracked object is still a
        # single map constraint. A second known square is a separate case.
        restored(20, VISIBLE)
        absent(21, (141,))
        absent(22, (141, *EXTERNAL))
        sample(23, 0, 0)
        restored(23, (141,))
        sample(24, -101, 0)
        absent(24, (141,))
        sample(25, -100, 0)
        restored(25, (141, *EXTERNAL))
        sample(26, -5, 0)
        sample(26, 0, 0, valid=False)
        absent(26, (141,))
        sample(27, 0, 0)
        restored(27, (141,))
        # A proper map TF remains sufficient without a matching IMU.
        direct = TransformStamped()
        direct.header.frame_id = CAMERA
        direct.child_frame_id = "map"
        direct.transform.rotation.x = 1.0
        direct.transform.rotation.w = 0.0
        broadcaster.sendTransform(direct)
        spin_for(node, 0.2)
        restored(28, (141,))
        assert rejected.isdisjoint(poses) and rejected.isdisjoint(transforms)
        return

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


def check_consensus(node, send, valid, verify, poses, transforms):
    valid(60, NEAR)
    # Repeat the original input with distinct stamps. Only diagnose the old
    # all-or-nothing rejection if both outputs work on either side of the gap.
    for seq in range(61, 64):
        send(seq, CONFLICT)
        spin_for(node, 0.15)
    valid(64, VISIBLE)
    if all(seq not in poses and seq not in transforms for seq in range(61, 64)):
        raise AssertionError("Rejected three consistent markers with one wrong known ID")
    for seq in range(61, 64):
        verify(seq, 3)

    # A translated observation rules out reusing the pose of the last good frame.
    valid(65, (210, *NEAR), count=3, shift=(32, -16))
    valid(66, (142, 210, 145, 143, 141), count=4)
    valid(67, (*EXTERNAL, *CONFLICT, 145, 146, *EXTERNAL), count=5)
    valid(68, (*EXTERNAL, 141, *EXTERNAL), count=1)
    seven = (*VISIBLE, 145, 146, 147)
    valid(69, seven)

    # Each outer square supports an opposite yaw. At either yaw both central
    # squares agree within tolerance. The whole observation has no common fit.
    ambiguous = (145, 146, 147, 148)

    def opposing_yaws(i):
        angle = math.radians({145: -12, 146: 12}.get(i, 0))
        c, s = math.cos(angle), math.sin(angle)
        return (pixels(i) - K[:2, 2]) @ np.array([[c, s], [-s, c]]) + K[:2, 2]

    def fits(ids, project):
        points = np.vstack([corners(i) for i in ids])
        points -= points.mean(axis=0)
        image = np.vstack([project(i) for i in ids]).astype(np.float32)
        ok, rv, tv = cv2.solvePnP(points, image, K, D, flags=cv2.SOLVEPNP_ITERATIVE)
        assert ok and np.all(points @ cv2.Rodrigues(rv)[0][2] + tv[2, 0] > 0)
        projected = cv2.projectPoints(points, rv, tv, K, D)[0].reshape(-1, 2)
        rms = np.sqrt(np.square(projected - image).sum(axis=1).reshape(-1, 4).mean(axis=1))
        # All synthetic observations here are squares of at least 48 px.
        squares = image.reshape(-1, 4, 2)
        return np.all(rms <= np.linalg.norm(squares[:, 1] - squares[:, 0], axis=1) / 4)

    assert not fits(ambiguous, opposing_yaws)
    assert fits((145, 147, 148), opposing_yaws) and fits((146, 147, 148), opposing_yaws)

    # A 48 px observation in place of an 80 px square misses each predicted
    # corner by sqrt(2)*16 px. This exceeds one tolerance (12), but not two.
    def moderate(i):
        image = pixels(i)
        return image.mean(axis=0) + 0.6 * (image - image.mean(axis=0)) if i == 147 else image

    assert not fits((*VISIBLE, 147), moderate)
    rejected = set()
    for ids, project in (
            ((143, 210), pixels),
            ((141, 143, 210, *EXTERNAL), pixels),
            ((*NEAR, 141), pixels),
            ((*CONFLICT, 141), pixels),
            ((*CONFLICT, 145, 146, 147), pixels),
            (EXTERNAL, pixels),
            (ambiguous, opposing_yaws),
            ((*VISIBLE, 147), moderate)):
        for _ in range(3):
            seq = 70 + len(rejected)
            rejected.add(seq)
            send(seq, ids, project)
            spin_for(node, 0.15)
    valid(100, CONFLICT, count=3, shift=(-16, 32))
    valid(101, VISIBLE)
    valid(102, (141,))
    spin_for(node, 0.2)
    assert rejected.isdisjoint(poses) and rejected.isdisjoint(transforms), (
        "Published a frame without unique support", sorted(rejected.intersection(poses)),
        sorted(rejected.intersection(transforms)))


def check_geometry(node, *, tilt=False, imu=False, consensus=False, single=False):
    qos = qos_profile_sensor_data
    calibration = node.create_publisher(CameraInfo, "/geometry_test/info", qos)
    detections = node.create_publisher(MarkerArray, "/geometry_test/markers", qos)
    poses, transforms, counts = {}, {}, {}

    def pose_received(message):
        assert message.header.frame_id == CAMERA
        poses[message.header.stamp.sec] = message.pose.pose
        counts[message.header.stamp.sec] = message.pose.covariance[0]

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
        check_imu(node, send, poses, transforms, single=single)
        return

    def verify(seq, count, shift=(0, 0)):
        spin_until(node, lambda: seq in poses and seq in transforms, f"Missing good frame {seq}")
        pose, tf = poses[seq], transforms[seq]
        expected = [shift[0] * HEIGHT / K[0, 0], shift[1] * HEIGHT / K[1, 1], HEIGHT]
        for pos, rot in ((pose.position, pose.orientation), (tf.translation, tf.rotation)):
            np.testing.assert_allclose([pos.x, pos.y, pos.z], expected, atol=1e-4)
            np.testing.assert_allclose([abs(rot.x), rot.y, rot.z, rot.w], [1, 0, 0, 0], atol=1e-4)
        if consensus:
            assert counts[seq] == count, (seq, counts[seq], count)

    def valid(seq, ids, *, count=None, shift=(0, 0)):
        send(seq, ids, lambda i: pixels(i) + shift)
        verify(seq, len(ids) if count is None else count, shift)

    if consensus:
        check_consensus(node, send, valid, verify, poses, transforms)
        return

    valid(10, NEAR)
    valid(11, VISIBLE)
    # Keep the original RC2 control. An accepted frame must be correct on both
    # outputs. The separate consensus test also requires publication.
    for seq in range(12, 15):
        send(seq, CONFLICT)
        spin_for(node, 0.15)
    valid(15, VISIBLE)
    valid(16, NEAR)
    valid(17, (141,))
    for seq in range(12, 15):
        if seq in poses or seq in transforms:
            try:
                verify(seq, 3)
            except AssertionError as error:
                raise AssertionError(f"Published a contradictory map frame {seq}") from error
    rejected = {18, 19, 20}
    for seq in sorted(rejected):
        send(seq, (141, 143, 210))
        spin_for(node, 0.15)
    valid(21, VISIBLE)
    spin_for(node, 0.2)
    assert rejected.isdisjoint(poses) and rejected.isdisjoint(transforms), (
        "Published a contradictory map frame", sorted(rejected.intersection(poses)),
        sorted(rejected.intersection(transforms)))


def main():
    if not __debug__ or {name for _, name in socket.if_nameindex()} != {"lo"}:
        raise RuntimeError("Run with assertions enabled in a loopback-only network namespace")
    if sys.argv[1:] not in ([], ["--tilt-only"], ["--imu-only"], ["--consensus-only"], ["--single-only"]):
        raise SystemExit("usage: check_geometry.py [--tilt-only | --imu-only | --consensus-only | --single-only]")
    single = "--single-only" in sys.argv
    imu = "--imu-only" in sys.argv or single
    consensus = "--consensus-only" in sys.argv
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
            "put_markers_count_to_covariance": consensus,
            "camera_info_topic": "/geometry_test/info", "markers_topic": "/geometry_test/markers",
        }, intra_process=True, remaps=remaps)
        check_geometry(node, tilt="--tilt-only" in sys.argv, imu=imu, consensus=consensus, single=single)


if __name__ == "__main__":
    main()
