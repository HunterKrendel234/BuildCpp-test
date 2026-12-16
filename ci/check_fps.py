"""Verify runtime detector limits on synthetic images in a loopback-only container."""

from contextlib import ExitStack
import math
import socket
import sys
import time

from clover_msgs.msg import MarkerArray
from rcl_interfaces.srv import GetParameters, SetParametersAtomically
import rclpy
from rclpy.parameter import Parameter, parameter_value_to_python
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

sys.path.insert(0, "/src/ws/src/clover_bringup/tests")
from check_graph import component_container, spin_for, spin_until


def stamp(message):
    value = message.header.stamp
    return value.sec * 10**9 + value.nanosec


def check_fps(node):
    set_client = node.create_client(SetParametersAtomically, "/aruco_detect/set_parameters_atomically")
    get_client = node.create_client(GetParameters, "/aruco_detect/get_parameters")
    for client in (set_client, get_client):
        assert client.wait_for_service(timeout_sec=5.0), "Detector parameter service unavailable"

    def update(accepted=True, **values):
        params = [Parameter(name, value=value).to_parameter_msg() for name, value in values.items()]
        future = set_client.call_async(SetParametersAtomically.Request(parameters=params))
        spin_until(node, future.done, "Detector parameter update timed out")
        result = future.result().result
        assert result.successful == accepted, (values, result.reason)

    qos = qos_profile_sensor_data
    images = node.create_publisher(Image, "/fps_test/image", qos)
    calibration = node.create_publisher(CameraInfo, "/fps_test/info", qos)
    attempts, debug = [], []
    node.create_subscription(MarkerArray, "/fps_test/markers", lambda msg: attempts.append(stamp(msg)), qos)
    node.create_subscription(Image, "/fps_test/debug", lambda msg: debug.append(stamp(msg)), qos)
    spin_until(node, lambda: images.get_subscription_count() and calibration.get_subscription_count()
               and node.count_publishers("/fps_test/markers") and node.count_publishers("/fps_test/debug"),
               "Synthetic inputs or detector outputs did not match")
    image = Image(width=128, height=96, encoding="mono8", step=128, data=bytes([255]) * (128 * 96))
    image.header.frame_id = "synthetic_camera"
    info = CameraInfo(width=image.width, height=image.height)
    info.header.frame_id = image.header.frame_id
    if "--observe-order" in sys.argv:
        # Characterize both builds separately. Keep the unmodified end-to-end
        # camera test and the strict first-frame regression in the full suite.
        spin_for(node, 0.15)
        image.header.stamp = node.get_clock().now().to_msg()
        first = stamp(image)
        images.publish(image)
        spin_for(node, 0.02)
        assert not attempts, "Unexpected detection before calibration"
        info.header.stamp = image.header.stamp
        calibration.publish(info)
        spin_for(node, 0.2)
        assert attempts in ([], [first]), "Unexpected delayed detection header"
        count = len(attempts)
        image.header.stamp = node.get_clock().now().to_msg()
        info.header.stamp = image.header.stamp
        calibration.publish(info)
        spin_for(node, 0.05)
        images.publish(image)
        spin_until(node, lambda: attempts[count:] == [stamp(image)], "Missing calibrated second frame")
        print(f"Image before calibration: {count}, calibration before next image: 1")
        return
    if "--disable-pending" in sys.argv or "--repeat-image" in sys.argv:
        image.header.stamp = node.get_clock().now().to_msg()
        initial = stamp(image)
        images.publish(image)
        spin_for(node, 0.02)
        if "--late-info" in sys.argv:
            info.header.stamp.sec = image.header.stamp.sec - 1
            calibration.publish(info)
            spin_for(node, 0.01)
        info.header.stamp = image.header.stamp
        assert not attempts, "Attempt before calibration"
        if "--disable-pending" in sys.argv:
            update(enabled=False)
            update(enabled=True)
            calibration.publish(info)
            spin_for(node, 0.15)
            assert not attempts, "Pending image survived disable"
        else:
            calibration.publish(info)
            spin_until(node, lambda: attempts == [initial], "Pending image was lost")
            images.publish(image)
            spin_for(node, 0.15)
            assert attempts == [initial], "Repeated image produced duplicate detection"
        # A fresh capture must still pass, even after the clock moves back.
        image.header.stamp = node.get_clock().now().to_msg()
        image.header.stamp.sec -= 1
        expected = attempts + [stamp(image)]
        images.publish(image)
        spin_until(node, lambda: attempts == expected, "Fresh frame after time reset was lost")
        # A zero stamp does not identify a unique capture.
        image.header.stamp.sec = image.header.stamp.nanosec = 0
        for _ in range(2):
            expected.append(0)
            images.publish(image)
            spin_until(node, lambda: attempts == expected, "Lost unstamped frame")
        return
    if "--late-info" in sys.argv or "--superseded" in sys.argv or "--expired" in sys.argv:
        info.header.stamp = node.get_clock().now().to_msg()
        spin_for(node, 0.01)
        capture = node.get_clock().now().to_msg()
        image.header.stamp = capture
        images.publish(image)
        spin_for(node, 0.02)
        calibration.publish(info)  # Earlier than the pending image.
        spin_for(node, 0.015)
        assert not attempts, "Processed pending image with the wrong calibration"
        if "--superseded" in sys.argv:
            image.header.stamp = node.get_clock().now().to_msg()
            images.publish(image)
            spin_until(node, lambda: attempts == [stamp(image)], "New image was lost")
        if "--expired" in sys.argv:
            spin_for(node, 0.12)
        info.header.stamp = capture
        calibration.publish(info)
        if "--late-info" in sys.argv:
            spin_until(node, lambda: attempts == [stamp(image)], "Older CameraInfo consumed pending image")
        spin_for(node, 0.12)
        calibration.publish(info)
        spin_for(node, 0.1)
        assert attempts == ([] if "--expired" in sys.argv else [stamp(image)]), attempts
        return
    # Deliberately invert callback order on startup, preserving the capture stamp.
    if "--cadence-only" not in sys.argv:
        image.header.stamp = node.get_clock().now().to_msg()
        images.publish(image)
        spin_for(node, 0.02)
        assert not attempts
        info.header.stamp = image.header.stamp
        calibration.publish(info)
        spin_until(node, lambda: attempts == [stamp(image)], "Lost first image before matching CameraInfo")
        spin_for(node, 0.15)
    for _ in range(3):
        info.header.stamp = node.get_clock().now().to_msg()
        calibration.publish(info)
        spin_for(node, 0.05)

    def measure(limit, debug_limit):
        # Oversample both limits so the synthetic source cannot hide a disabled limiter.
        source_hz, seconds = 60, 2.5
        attempts.clear()
        debug.clear()
        sent = set()
        start = time.monotonic()
        index = 0
        while index < source_hz * seconds:
            spin_for(node, start + index / source_hz - time.monotonic())
            elapsed = time.monotonic() - start
            if elapsed >= seconds:
                break
            image.header.stamp = node.get_clock().now().to_msg()
            sent.add(stamp(image))
            images.publish(image)
            index = max(index + 1, int(elapsed * source_hz) + 1)
        spin_for(node, 0.2)
        assert len(sent) >= 0.8 * source_hz * seconds, "Insufficient synthetic input rate"
        assert len(set(attempts)) == len(attempts) and set(attempts) <= sent, "Repeated or unknown capture"
        assert len(set(debug)) == len(debug) and set(debug) <= sent, "Repeated or unknown debug capture"
        rate, debug_rate = len(attempts) / seconds, len(debug) / seconds
        print(f"max_fps={limit:g}, debug_fps={debug_limit:g}, measured {rate:.1f} and {debug_rate:.1f} Hz",
              flush=True)
        if limit:
            assert abs(rate - limit) <= limit * 0.2, f"cadence mismatch at {limit:g} Hz, measured {rate:.1f} Hz"
        else:
            assert len(attempts) >= 0.85 * len(sent), "Zero must remove the detection limit"
        assert abs(debug_rate - debug_limit) <= debug_limit * 0.25, (debug_rate, debug_limit)

    measure(15, 10)
    update(max_fps=30.0, debug_fps=5.0)
    measure(30, 5)
    update(max_fps=15.0, debug_fps=10.0)
    for invalid in ({"max_fps": -1.0}, {"max_fps": math.nan}, {"debug_fps": 0.0},
                    {"debug_fps": math.inf}, {"enabled": False, "max_fps": 1.0, "length": -1.0}):
        update(False, **invalid)
    names = ["enabled", "max_fps", "debug_fps", "length"]
    future = get_client.call_async(GetParameters.Request(names=names))
    spin_until(node, future.done, "Detector parameter read timed out")
    actual = [parameter_value_to_python(value) for value in future.result().values]
    assert actual == [True, 15.0, 10.0, 0.22], actual
    measure(15, 10)
    update(max_fps=0.0)
    measure(0, 10)


def main():
    if not __debug__ or {name for _, name in socket.if_nameindex()} != {"lo"}:
        raise RuntimeError("Run with assertions enabled in a loopback-only network namespace")
    rclpy.init(args=[])
    with ExitStack() as cleanup:
        cleanup.callback(rclpy.try_shutdown)
        node = rclpy.create_node("clover_fps_test")
        cleanup.callback(node.destroy_node)
        load = component_container(node, cleanup, "test_fps")
        load("aruco_pose", "ArucoDetectNode", {
            "image_topic": "/fps_test/image", "camera_info_topic": "/fps_test/info",
            "send_tf": False, "estimate_poses": False, "use_map_markers": False,
            "max_fps": 0.0 if {"--superseded", "--disable-pending", "--repeat-image"} & set(sys.argv) else 15.0,
            "debug_fps": 10.0,
        }, intra_process=True, remaps=["/aruco_detect/markers:=/fps_test/markers",
                                      "/aruco_detect/debug:=/fps_test/debug"])
        check_fps(node)


if __name__ == "__main__":
    main()
