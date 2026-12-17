"""Run hash-pinned v0.24 examples through the installed ROS 2 services, in CI only."""
import math
import os
from pathlib import Path
import subprocess
import sys
import time

sys.path.insert(0, "/src/ws/src/clover_bringup/tests")
sys.path.insert(0, "/ci")
from check_legacy_flight import EXAMPLES, checked_program
from height_fixture import HeightFixture, isolated


def main(name):
    isolated()
    if name not in EXAMPLES or not Path("/.dockerenv").is_file() or not Path("/bench/test.sh").is_file():
        raise RuntimeError("Requires the isolated test container and a verified example")
    if os.environ.get("ROS_DOMAIN_ID") not in {"70", "71", "72"}:
        raise RuntimeError("Wrong isolation domain")
    checked_program(name)
    import rclpy
    from ament_index_python.packages import get_package_prefix
    from clover_msgs.msg import NavTarget
    from geometry_msgs.msg import PoseStamped, TransformStamped
    from mavros_msgs.msg import PositionTarget, State
    from mavros_msgs.srv import CommandBool, SetMode
    from std_srvs.srv import Trigger
    from tf2_ros import TransformBroadcaster
    from check_graph import stop_component, spin_until, spin_for

    rclpy.init()
    node = rclpy.create_node("example_fixture")
    fc = "/example_mock/"
    modes, arms, goals, outputs = [], [], [], []
    state = State(connected=True, armed=False, mode="STABILIZED")
    heart = node.create_publisher(State, fc + "state", 10)
    pose = node.create_publisher(PoseStamped, fc + "local_position/pose", 10)
    registration = node.create_publisher(TransformStamped, "/vpe_publisher/registration", 10)
    tf = TransformBroadcaster(node)
    fixture = HeightFixture(node, "example_mock", 0.1, publish_pose=False, manual=True)
    origin = (-0.5, 0.25, 0.1)
    actual = origin
    last = time.monotonic()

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
        arms.append(request.value)
        state.armed = request.value
        heartbeat()
        response.success = True
        return response

    def xyz(point):
        return point.x, point.y, point.z

    def target(msg):
        if msg.active:
            item = (msg.frame_id, xyz(msg.position_in_map))
            if not goals or goals[-1] != item:
                goals.append(item)

    def setpoint(msg):
        assert msg.coordinate_frame == PositionTarget.FRAME_LOCAL_NED
        assert msg.type_mask in (0x9F8, 0x5F8), "Unexpected velocity fallback"
        outputs.append(xyz(msg.position))

    def update():
        # Ideal tracking of the most recent *published* position. No direct
        # access to service requests and no hardware or external FCU connection.
        nonlocal actual, last
        tick = time.monotonic()
        old = actual
        if outputs and state.armed and state.mode == "OFFBOARD":
            actual = outputs[-1]
        fixture.range = fixture.z = actual[2]
        fixture.vz = (actual[2] - old[2]) / (tick - last)
        last = tick
        stamp = node.get_clock().now().to_msg()
        fixture.send(stamp)
        msg = PoseStamped()
        msg.header.frame_id, msg.header.stamp = "map", stamp
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = actual
        msg.pose.orientation.w = 1.0
        pose.publish(msg)
        frames = []
        for parent, child, offset in (("map", "base_link", actual),
                                      ("map", "aruco_map", (0.0, 0.5, 0.0)),
                                      ("aruco_map", "aruco_0", (0.25, -0.25, 0.0))):
            t = TransformStamped()
            t.header.frame_id, t.header.stamp, t.child_frame_id = parent, stamp, child
            t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = offset
            t.transform.rotation.w = 1.0
            frames.append(t)
            if child == "aruco_map":
                registration.publish(t)
        tf.sendTransform(frames)

    node.create_service(SetMode, fc + "set_mode", mode)
    node.create_service(CommandBool, fc + "cmd/arming", arm)
    node.create_subscription(PositionTarget, fc + "setpoint_raw/local", setpoint, 50)
    node.create_subscription(NavTarget, "/simple_offboard/target", target, 10)
    node.create_timer(0.1, heartbeat)
    node.create_timer(0.04, update)
    ready = node.create_client(Trigger, "/simple_offboard/height_ready")
    exe = Path(get_package_prefix("clover_core")) / "lib/clover_core/simple_offboard"
    server = subprocess.Popen([str(exe), "--ros-args", "-p", "mavros:=example_mock",
                               "-p", "terrain_frame_mode:=range"], start_new_session=True)
    script = None
    try:
        assert ready.wait_for_service(timeout_sec=5.0)
        spin_for(node, 3.0)
        f = ready.call_async(Trigger.Request())
        spin_until(node, f.done, "No height result")
        assert f.result().success, f.result().message
        # Keep rospy, service discovery, timers and script bytes unmodified.
        script = subprocess.Popen([sys.executable, "-B", "-c",
                                   "import sys; sys.path.insert(0, '/ci'); "
                                   "from check_legacy_flight import checked_program; "
                                   "exec(checked_program(sys.argv.pop()))", name], start_new_session=True)
        spin_until(node, lambda: script.poll() is not None, "Example did not finish", timeout=30)
        spin_for(node, 0.25)
        assert script.returncode == 0
        assert modes == ["OFFBOARD", "AUTO.LAND"] and arms == [True], (modes, arms)
        assert outputs and len(goals) == (3 if name == "flight_marker.py" else 2), goals
        assert goals[0][0] == "body" and math.dist(goals[0][1], (-0.5, 0.25, 1.1)) < 1e-4
        if name == "flight_marker.py":
            assert goals[1][0] == "aruco_0" and math.dist(goals[1][1], (0.25, 0.25, 1.0)) < 1e-4
            assert goals[2][0] == "aruco_map" and math.dist(goals[2][1], (1.0, 1.5, 1.0)) < 1e-4
        else:
            assert goals[1][0] == "body" and math.dist(goals[1][1][:2], (0.5, 0.25)) < 1e-4
            # navigate_wait sends the next relative leg inside a 20 cm arrival sphere.
            assert abs(goals[1][1][2] - 1.1) <= (0.2 if name == "navigate_wait.py" else 1e-4)
        limit = 0.2 if name == "navigate_wait.py" else 1e-4
        for _, goal in goals:
            assert min(math.dist(p, goal) for p in outputs) <= limit, goal
        assert math.dist(actual, goals[-1][1]) <= limit, actual
        print("Running verified ROS example passed", name, goals, len(outputs), flush=True)
    finally:
        if script is not None:
            stop_component(script)
        stop_component(server)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main(sys.argv[1])
