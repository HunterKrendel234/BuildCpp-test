"""Exercise loss, acquisition and recovery of aligned ArUco vision in isolated ROS."""
import math
import os
from pathlib import Path
import struct
import subprocess
import sys
import time

sys.path.insert(0, "/src/ws/src/clover_bringup/tests")
from height_fixture import HeightFixture, isolated


PROFILE = {
    "EKF2_AID_MASK": 26, "EKF2_HGT_MODE": 2, "SENS_IMU_MODE": 1, "EKF2_MULTI_IMU": 0,
    "MAV_ODOM_LP": 0, "EKF2_EVP_NOISE": 0.10, "EKF2_EVA_NOISE": 0.08726646,
    "EKF2_RNG_NOISE": 0.10, "EKF2_EV_DELAY": 0.0,
}


def main():
    isolated()
    if (os.environ.get("ROS_DOMAIN_ID") != "74" or os.uname().machine != "aarch64"
            or not Path("/.dockerenv").is_file() or not Path("/bench/test.sh").is_file()):
        raise RuntimeError("Requires the isolated ARM64 test container and dedicated vision domain")
    import rclpy
    from ament_index_python.packages import get_package_prefix
    from clover_msgs.msg import NavTarget
    from clover_msgs.srv import GetTelemetry, Navigate, SetPosition, SetVelocity
    from geometry_msgs.msg import PoseStamped, TransformStamped
    from mavros_msgs.msg import Mavlink, ParamEvent, PositionTarget, State
    from mavros_msgs.srv import CommandBool, SetMode
    from rcl_interfaces.srv import GetParameters
    from rclpy.parameter import Parameter
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_parameter_events
    from std_srvs.srv import Trigger
    from tf2_msgs.msg import TFMessage
    from tf2_ros import TransformBroadcaster
    from check_graph import stop_component, spin_until, spin_for

    rclpy.init()
    node = rclpy.create_node("vision_fixture")
    fc = "/example_mock/"
    state = State(connected=True, armed=False, mode="STABILIZED", system_status=3)
    heart = node.create_publisher(State, fc + "state", 10)
    pose = node.create_publisher(PoseStamped, fc + "local_position/pose", 10)
    vision = node.create_publisher(PoseStamped, "/vpe_publisher/aligned_vision", 10)
    registration = node.create_publisher(TransformStamped, "/vpe_publisher/registration", 10)
    tf = TransformBroadcaster(node)
    # Jazzy's Python StaticTransformBroadcaster retains the FIRST value
    # per child. Model the C++ VPE broadcaster, which replaces that value.
    static_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    markers = node.create_publisher(TFMessage, "/tf_static", static_qos)
    received_offsets = []

    def observe_map(message):
        for item in message.transforms:
            if item.child_frame_id == "aruco_map":
                received_offsets.append(item.transform.translation.z)

    node.create_subscription(TFMessage, "/tf_static", observe_map, static_qos)
    height = HeightFixture(node, "example_mock", 0.1, publish_pose=False, manual=True)
    height.odom = False  # Publish the full PX4 pose and covariance below.
    modes, arms, outputs, targets, flags = [], [], [], [], []
    velocities = []
    queried = set()
    actual = (0.25, -0.25, 0.1)
    armed_at = None
    tick, last_us, status_us = 0, 0, 0
    camera_tick, reset_tick = None, None
    counter, offset = 0, 0.0
    increment, reset_z = 2, 0.0
    vision_ticks = []
    map_position = (0.5, -0.5, 0.0)

    def parameters(request, response):
        queried.update(request.names)
        response.values = [Parameter(name, value=PROFILE.get(name)).get_parameter_value()
                           for name in request.names]
        return response

    def heartbeat():
        state.header.stamp = node.get_clock().now().to_msg()
        heart.publish(state)

    def mode(request, response):
        modes.append(request.custom_mode)
        state.mode = request.custom_mode
        heartbeat()
        response.mode_sent = True
        return response

    def arm(request, response):
        nonlocal armed_at
        arms.append(request.value)
        state.armed = request.value
        state.system_status = 4 if state.armed else 3
        heartbeat()
        armed_at = time.monotonic()
        response.success = True
        return response

    def xyz(point):
        return point.x, point.y, point.z

    def setpoint(msg):
        assert msg.coordinate_frame == PositionTarget.FRAME_LOCAL_NED
        if msg.type_mask == 0xDC7:
            assert xyz(msg.velocity) == (0.0, 0.0, 0.0)
            outputs.append(None)
        elif msg.type_mask in (0x9C7, 0x5C7):
            velocities.append(xyz(msg.velocity))
        else:
            assert msg.type_mask in (0x9F8, 0x5F8), msg
            outputs.append(xyz(msg.position))

    def transform(stamp, parent, child, position):
        t = TransformStamped()
        t.header.frame_id, t.header.stamp, t.child_frame_id = parent, stamp, child
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = position
        t.transform.rotation.w = 1.0
        return t

    def publish_map(stamp, z, floor=0.0, degrees=0.0):
        nonlocal map_position
        map_position = (0.5, -0.5, z)
        child = transform(stamp, "aruco_map", "floor", (0.0, 0.0, floor))
        child.transform.rotation.z = math.sin(math.radians(degrees) / 2)
        child.transform.rotation.w = math.cos(math.radians(degrees) / 2)
        markers.publish(TFMessage(transforms=[
            transform(stamp, "map", "aruco_map", map_position),
            transform(stamp, "aruco_map", "aruco_0", (0.0, 0.0, 0.0)),
            transform(stamp, "aruco_map", "aruco_1", (0.5, 0.25, 0.0)),
            child,
            transform(stamp, "map", "local_floor", (0.5, -0.5, 0.0)),
        ]))

    def wire(stamp, msgid, data):
        msg = Mavlink(magic=253, framing_status=Mavlink.FRAMING_OK, sysid=1, compid=1,
                      msgid=msgid, len=len(data))
        msg.header.frame_id, msg.header.stamp = "ep:1000", stamp
        msg.payload64 = list(struct.unpack(f"<{(len(data)+7)//8}Q", data + bytes(-len(data) % 8)))
        height.source.publish(msg)

    def update():
        nonlocal tick, actual, status_us, last_us, counter, offset
        tick += 1
        stamp = node.get_clock().now().to_msg()
        us = time.monotonic_ns() // 1000 - height.boot
        dt, last_us = (us - last_us) * 1e-6, us
        old = actual
        if state.armed and state.mode == "OFFBOARD" and outputs and outputs[-1] and not offset:
            # Limit tracking speed independently of the requested goal.
            goal = outputs[-1]
            fraction = min(1.0, 0.5 * dt / max(math.dist(actual, goal), 1e-9))
            actual = tuple(a + (b - a) * fraction for a, b in zip(old, goal))
        east, north, up = actual
        ve, vn, vu = ((a - b) / dt for a, b in zip(actual, old))
        if tick == reset_tick:
            counter += increment
            offset += reset_z
        local = (east, north, up + offset)
        msg = PoseStamped()
        msg.header.frame_id, msg.header.stamp = "map", stamp
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = local
        msg.pose.orientation.w = 1.0
        visible = camera_tick is not None and tick >= camera_tick
        if visible:
            if tick == camera_tick and counter == 0:
                publish_map(stamp, 0.0)
            registration.publish(transform(stamp, "map", "aruco_map", map_position))
            vision.publish(msg)
            vision_ticks.append(tick)
        if tick % 4 == 0:
            # ESTIMATOR_STATUS at 5 Hz. Use the same FCU time as ODOMETRY.
            assert not status_us or 0 < us - status_us <= 350_000
            status_us = us
            value = 0x37F if visible else 0x16F
            if not flags or flags[-1] != value:
                flags.append(value)
            wire(stamp, 230, struct.pack("<Q8fH", us, *([0.0] * 8), value))
        data = bytearray(232)
        q = math.sqrt(0.5)
        # Position in NED, yaw=0 in ENU, velocity in BODY_FRD.
        struct.pack_into("<Q10f", data, 0, us, north, east, -local[2], q, 0.0, 0.0, q, ve, -vn, -vu)
        variance = 0.005 if visible and tick >= reset_tick else 0.008
        for index, value in ((0, variance), (6, variance), (11, 0.0015)):
            struct.pack_into("<f", data, 60 + 4 * index, value)
        struct.pack_into("<BBBB", data, 228, 1, 12, counter, 8)
        wire(stamp, 331, data)
        height.range = up
        height.send(stamp)
        pose.publish(msg)
        tf.sendTransform(transform(stamp, "map", "base_link", local))

    node.create_publisher(ParamEvent, fc + "param/event", qos_profile_parameter_events)
    node.create_service(GetParameters, fc + "param/get_parameters", parameters)
    node.create_service(SetMode, fc + "set_mode", mode)
    node.create_service(CommandBool, fc + "cmd/arming", arm)
    node.create_subscription(PositionTarget, fc + "setpoint_raw/local", setpoint, 50)
    node.create_subscription(NavTarget, "/simple_offboard/target", targets.append, 50)
    node.create_timer(0.1, heartbeat)
    node.create_timer(0.05, update)
    ready = node.create_client(Trigger, "/simple_offboard/height_ready")
    navigate = node.create_client(Navigate, "/navigate")
    velocity = node.create_client(SetVelocity, "/set_velocity")
    position = node.create_client(SetPosition, "/set_position")
    telemetry = node.create_client(GetTelemetry, "/get_telemetry")

    def call(client, request):
        future = client.call_async(request)
        spin_until(node, future.done, f"No response for {client.srv_name}", timeout=7)
        return future.result()

    def command(frame, x, y, z, auto=False):
        return call(navigate, Navigate.Request(frame_id=frame, x=x, y=y, z=z, speed=0.4,
                                               yaw=math.nan, auto_arm=auto))

    def arrived(frame, goal):
        spin_until(node, lambda: (math.dist(actual, goal) < 1e-4 and targets and targets[-1].active
                                  and targets[-1].frame_id == frame), f"Did not reach {frame}")
        assert targets[-1].active and targets[-1].frame_id == frame, targets[-1]
        assert math.dist(xyz(targets[-1].position_in_map), goal) < 1e-4
        error = call(telemetry, GetTelemetry.Request(frame_id="navigate_target"))
        assert error.connected and math.dist(xyz(error), (0.0, 0.0, 0.0)) < 0.05, error

    def acquire(first=False, poll=False):
        nonlocal camera_tick, reset_tick
        # Align the two counter changes to opposite sides of the 5 Hz status edge.
        spin_until(node, lambda: tick % 4 == 0 and flags[-1] == 0x16F, "No low estimator status")
        camera_tick = tick + (1 if first else 2)
        reset_tick = tick + (2 if first else 5)
        if poll:
            spin_until(node, lambda: tick >= reset_tick + 1, "Missing reset")
            error = call(telemetry, GetTelemetry.Request(frame_id="navigate_target"))
            assert error.connected and all(math.isfinite(x) for x in xyz(error)), error
            if first:
                assert error.z < -0.1, "Premature target arrival while climbing"
        spin_until(node, lambda: tick >= reset_tick + 10, "Vision transition timed out")
        # A fresh camera observation must follow the changed ODOMETRY.
        assert reset_tick + 1 in vision_ticks and reset_tick + 2 in vision_ticks
        assert flags[-1] == 0x37F

    def new_flight():
        nonlocal actual, camera_tick, reset_tick, offset, increment, reset_z
        # Only the test FCU reports a fresh disarmed heartbeat. Do not clear
        # the controller or bypass the continuous ground qualification window.
        state.mode, state.armed, state.system_status = "STABILIZED", False, 3
        camera_tick = reset_tick = None
        actual = (0.5, -0.5, 0.1)
        offset, increment, reset_z = 0.0, 2, 0.0
        heartbeat()
        spin_for(node, 2.7)
        result = call(ready, Trigger.Request())
        assert result.success, result.message
        result = command("body", 0.0, 0.0, 0.4, auto=True)
        assert result.success, result.message
        arrived("body", (0.5, -0.5, 0.5))

    def stopped(begin, reason, expected_z=0.5):
        spin_until(node, lambda: None in outputs[begin:] and not targets[-1].active, reason)
        spin_for(node, 0.45)
        assert not call(ready, Trigger.Request()).success
        assert not command("aruco_1", 0.0, 0.0, 0.5).success
        error = call(telemetry, GetTelemetry.Request(frame_id="navigate_target"))
        assert error.connected and math.isnan(error.z)
        assert outputs[begin:].count(None) == 1 and outputs[-1] is None
        assert all(p is None or math.dist(p, (0.5, -0.5, expected_z)) < 1e-4
                   for p in outputs[begin:]), (reason, outputs[begin:])
        print("Rejected", reason, flush=True)

    exe = Path(get_package_prefix("clover_core")) / "lib/clover_core/simple_offboard"
    server = subprocess.Popen([str(exe), "--ros-args", "-p", "mavros:=example_mock",
                               "-p", "terrain_frame_mode:=range"], start_new_session=True)
    try:
        assert ready.wait_for_service(timeout_sec=5.0)
        spin_for(node, 3.0)
        response = call(ready, Trigger.Request())
        assert response.success, response.message
        assert not state.armed and flags == [0x16F] and not outputs
        response = command("body", 0.0, 0.0, 0.8, auto=True)
        assert response.success and armed_at is not None, response.message
        spin_until(node, lambda: time.monotonic() - armed_at >= 0.5, "No takeoff")
        assert 0.1 < actual[2] < 0.9 and targets[-1].active
        begin = len(outputs)
        acquire(first=True, poll=True)
        arrived("body", (0.25, -0.25, 0.9))
        assert outputs[begin:].count(None) <= 1
        assert PROFILE.keys() <= queried, queried
        print("Vision acquired during body climb, counter +2 before status rise", flush=True)

        for frame, x, y, goal in (("aruco_0", 0.0, 0.0, (0.5, -0.5, 0.9)),
                                  ("aruco_1", 0.0, 0.0, (1.0, -0.25, 0.9)),
                                  ("aruco_map", 0.25, 0.375, (0.75, -0.125, 0.9))):
            response = command(frame, x, y, 0.9)
            assert response.success, (frame, response.message)
            arrived(frame, goal)
        camera_tick = None
        begin = len(outputs)
        spin_for(node, 6.3)
        assert len(outputs) > begin and all(p and math.dist(p, goal) < 1e-4 for p in outputs[begin:])
        arrived("aruco_map", goal)
        begin = len(outputs)
        acquire(poll=True)
        assert outputs[begin:] and outputs[begin:].count(None) <= 1
        assert outputs[-1] and math.dist(outputs[-1], goal) < 1e-4
        arrived("aruco_map", goal)
        response = command("aruco_0", 0.0, 0.0, 0.9)
        assert response.success, response.message
        arrived("aruco_0", (0.5, -0.5, 0.9))
        assert counter == 4 and flags == [0x16F, 0x37F, 0x16F, 0x37F]
        print("ArUco route and map hold survived darkness, counter +2 after status rise", flush=True)

        # A concurrent vertical reset must still terminate the stream.
        camera_tick = None
        counter += 1
        offset = -4.582596
        begin = len(outputs)
        spin_until(node, lambda: None in outputs[begin:] and not targets[-1].active, "No reset brake")
        spin_for(node, 6.3)
        acquire()
        response = command("aruco_1", 0.0, 0.0, 0.9)
        assert not response.success
        error = call(telemetry, GetTelemetry.Request(frame_id="navigate_target"))
        assert error.connected and math.isnan(error.z)
        spin_for(node, 0.5)
        assert outputs[begin:].count(None) == 1 and outputs[-1] is None
        assert not targets[-1].active and arms == [True] and modes == ["OFFBOARD"]
        print("Vertical reset blocked resumption even after vision recovery", response.message, flush=True)

        # A cached static TF from the previous flight must not be sufficient
        # to start a new marker goal, or invalidate the independent body goal.
        new_flight()
        begin, previous = len(outputs), len(targets)
        response = command("aruco_0", 0.0, 0.0, 0.5)
        assert not response.success and "No current ArUco registration" in response.message, response
        response = command("floor", 0.0, 0.0, 0.5)
        assert not response.success and "No current ArUco registration" in response.message, response
        response = call(velocity, SetVelocity.Request(frame_id="aruco_map", vx=1.0, yaw=math.nan))
        assert not response.success and "No current ArUco registration" in response.message, response
        spin_until(node, lambda: len(targets) > previous and len(outputs) > begin,
                   "Rejected marker command interrupted body stream")
        arrived("body", (0.5, -0.5, 0.5))
        assert all(t.active and t.frame_id == "body" for t in targets[previous:])
        assert all(p and math.dist(p, (0.5, -0.5, 0.5)) < 1e-4 for p in outputs[begin:])
        acquire(first=True)
        response = command("aruco_0", 0.0, 0.0, 0.5)
        assert response.success, response.message
        arrived("aruco_0", (0.5, -0.5, 0.5))
        print("Marker goal required fresh registration after disarm; body goal preserved", flush=True)

        # Re-anchoring after darkness can change the static board transform
        # even with continuous local height and an unchanged reset counter.
        camera_tick = None
        spin_for(node, 3.3)
        assert targets[-1].active and outputs[-1]
        begin = len(outputs)
        publish_map(node.get_clock().now().to_msg(), 0.6)
        spin_until(node, lambda: received_offsets[-2:] == [0.0, 0.6], "Test TF was not replaced")
        stopped(begin, "static map -> aruco_map jump under aruco_0")
        publish_map(node.get_clock().now().to_msg(), 0.0)

        for delta, jump in ((3, 0.0), (2, -4.582596)):
            new_flight()
            begin = len(outputs)
            increment, reset_z = delta, jump
            acquire(first=True)
            stopped(begin, f"vision with reset +{delta}, Z change {jump}")
        # A local Show floor is independent of ArUco. Its namesake below
        # the board inherits registration and cumulative projection limits.
        new_flight()
        response = command("local_floor", 0.0, 0.0, 0.5)
        assert response.success, response.message
        arrived("local_floor", (0.5, -0.5, 0.5))
        acquire(first=True)
        response = command("floor", 0.0, 0.0, 0.5)
        assert response.success, response.message
        arrived("floor", (0.5, -0.5, 0.5))
        publish_map(node.get_clock().now().to_msg(), 0.0, floor=0.06)
        arrived("floor", (0.5, -0.5, 0.56))
        # A new Show frame with the same numerical coordinates must not
        # authorize another drift increment by replacing the reference.
        response = call(position, SetPosition.Request(frame_id="floor", z=0.5, yaw=math.nan))
        assert response.success, response.message
        arrived("floor", (0.5, -0.5, 0.56))
        begin = len(outputs)
        publish_map(node.get_clock().now().to_msg(), 0.0, floor=0.12)
        stopped(begin, "cumulative projection drift in Show floor", expected_z=0.56)
        assert not velocities
        # A change in the orientation of floor can rotate velocity without
        # changing either the origin or the orientation of aruco_map.
        for use_velocity in (False, True):
            publish_map(node.get_clock().now().to_msg(), 0.0)
            new_flight()
            acquire(first=True)
            if use_velocity:
                client = velocity
                request = SetVelocity.Request(frame_id="floor", vx=1.0, yaw=math.nan)
            else:
                client = position
                request = SetPosition.Request(frame_id="floor", z=0.5, yaw=0.0)
            response = call(client, request)
            assert response.success, response.message
            publish_map(node.get_clock().now().to_msg(), 0.0, degrees=3)
            spin_for(node, 0.25)
            if use_velocity:
                assert velocities and 0.05 < velocities[-1][1] < 0.06, velocities
            response = call(client, request)
            assert response.success, response.message
            begin = len(outputs)
            publish_map(node.get_clock().now().to_msg(), 0.0, degrees=6)
            stopped(begin, f"rotated Show floor, velocity={use_velocity}")
            assert all(abs(v[1]) < 0.06 for v in velocities), velocities
        assert arms == [True] * 7 and modes == ["OFFBOARD"] * 7, (arms, modes)
    finally:
        stop_component(server)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
