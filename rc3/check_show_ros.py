"""Clever Show wire packets -> installed client -> simple_offboard -> isolated ROS FCU fixture."""
import math
import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import threading
import time
from unittest.mock import patch

sys.path.insert(0, "/src/ws/src/clover_bringup/tests")
from height_fixture import HeightFixture, isolated


CSV = b"""show
delay,0.2
0,0,0,0.10,0,0,0,0
delay,1.8
1,0,0,0.625,0,0,0,0
delay,0.6
2,0.25,0,0.625,0,0,0,0
3,0.50,-0.25,0.625,0,0,0,0
"""
POINTS = [(0.0, 0.0, 0.1), (0.0, 0.0, 0.625), (0.25, 0.0, 0.625), (0.5, -0.25, 0.625)]


def check(node, show):
    from ament_index_python.packages import get_package_prefix
    from clover_msgs.msg import NavTarget
    from clover_show.protocol import StreamDecoder, create_action_message, create_message
    from geometry_msgs.msg import PoseStamped, TransformStamped
    from mavros_msgs.msg import PositionTarget, State
    from mavros_msgs.srv import CommandBool, SetMode
    from tf2_ros import TransformBroadcaster
    from check_graph import stop_component, spin_until, spin_for

    fc = "/show_mock/"
    state = State(connected=True, armed=False, mode="STABILIZED", system_status=3)
    heart = node.create_publisher(State, fc + "state", 10)
    pose = node.create_publisher(PoseStamped, fc + "local_position/pose", 10)
    tf = TransformBroadcaster(node)
    height = HeightFixture(node, "show_mock", 0.1, publish_pose=False, manual=True)
    modes, arms, landed_from, outputs, targets = [], [], [], [], []
    actual, last, offset = POINTS[0], time.monotonic(), 0.0

    def heartbeat():
        state.header.stamp = node.get_clock().now().to_msg()
        heart.publish(state)

    def mode(request, response):
        state.mode = request.custom_mode
        modes.append(state.mode)
        if state.mode == "AUTO.LAND":
            landed_from.append(actual)
        heartbeat()
        response.mode_sent = True
        return response

    def arm(request, response):
        arms.append(request.value)
        state.armed = request.value
        state.system_status = 4 if state.armed else 3
        heartbeat()
        response.success = True
        return response

    def setpoint(msg):
        assert msg.coordinate_frame == PositionTarget.FRAME_LOCAL_NED
        if msg.type_mask == 0xDC7:
            assert (msg.velocity.x, msg.velocity.y, msg.velocity.z) == (0.0, 0.0, 0.0)
            outputs.append(None)
        else:
            assert msg.type_mask in (0x9F8, 0x5F8), msg
            p = msg.position
            outputs.append((p.x, p.y, p.z))

    def update():
        # Follow only positions received from the installed publisher. The
        # range remains physical when the estimator's vertical origin changes.
        nonlocal actual, last
        now = time.monotonic()
        dt, last = now - last, now
        old_z = actual[2]
        if state.armed and state.mode == "AUTO.LAND":
            actual = (*actual[:2], max(POINTS[0][2], old_z - dt))
            if actual[2] == POINTS[0][2]:
                state.armed, state.system_status = False, 3
                heartbeat()
        elif state.armed and state.mode == "OFFBOARD" and outputs and outputs[-1] and not offset:
            x, y, z = outputs[-1]
            actual = (x, y, old_z + max(-dt, min(dt, z - old_z)))
        height.range = actual[2]
        height.z = actual[2] + offset
        height.vz = (actual[2] - old_z) / dt
        stamp = node.get_clock().now().to_msg()
        height.send(stamp)
        msg = PoseStamped()
        msg.header.frame_id, msg.header.stamp = "map", stamp
        local = (actual[0], actual[1], height.z)
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = local
        msg.pose.orientation.w = 1.0
        pose.publish(msg)
        transform = TransformStamped()
        transform.header, transform.child_frame_id = msg.header, "base_link"
        shift = transform.transform.translation
        shift.x, shift.y, shift.z = local
        transform.transform.rotation.w = 1.0
        tf.sendTransform(transform)

    node.create_service(SetMode, fc + "set_mode", mode)
    node.create_service(CommandBool, fc + "cmd/arming", arm)
    node.create_subscription(PositionTarget, fc + "setpoint_raw/local", setpoint, 50)
    node.create_subscription(NavTarget, "/simple_offboard/target", lambda msg: targets.append(msg.active), 10)
    node.create_timer(0.1, heartbeat)
    node.create_timer(0.04, update)
    decoder = StreamDecoder()
    runner = show.runner

    def deliver(packet):
        # The network workers are never started. Exercise the same decoder
        # and client message handler used by the socket reader.
        assert not decoder.feed(packet[:1])
        [(header, payload)] = decoder.feed(packet[1:])
        show.network._process_message(header, payload)

    def start(delay=0.2):
        previous = runner._thread
        deliver(create_action_message("start", kwargs={"time": time.time() + delay}))
        assert runner._thread and runner._thread is not previous, runner.last_task

    def finish():
        spin_until(node, lambda: not runner._thread.is_alive(), "Show did not finish", timeout=10)
        spin_for(node, 0.2)

    def route():
        # The pre-arm local pose is float64, the matching Show request float32.
        points = []
        for item in outputs:
            if not points or item is None or points[-1] is None or math.dist(item, points[-1]) > 1e-6:
                points.append(item)
        return points

    exe = Path(get_package_prefix("clover_core")) / "lib/clover_core/simple_offboard"
    server = subprocess.Popen([str(exe), "--ros-args", "-p", "mavros:=show_mock",
                               "-p", "terrain_frame_mode:=range"], start_new_session=True)
    try:
        services = ("get_telemetry", "height_ready", "set_position", "land")
        spin_until(node, lambda: show.connected_state() and all(
            show.control.clients[key].service_is_ready() for key in services), "Missing Show endpoints")
        deliver(create_message(CSV, "binary", "message", {"action": "filetransfer", "filepath": "animation.csv"}))
        assert show.animation.state == "OK", show.animation.state
        spin_for(node, 2.6)

        # Even a complete recovery before the first frame invalidates Start.
        start(1.0)
        deliver(create_action_message("pause"))
        spin_until(node, lambda: runner.last_task == "paused", "Start was not prepared")
        session = runner.height_session
        assert session
        height.counter += 1
        spin_for(node, 2.6)
        assert show.height_session() != session
        deliver(create_action_message("resume"))
        finish()
        assert runner.cancelled and "Height reference changed" in runner.last_task, runner.last_task
        assert not outputs and not arms and not modes and not any(targets)
        print("Show cancelled scheduled Start after height recovery", flush=True)

        start()
        finish()
        assert not runner.cancelled and runner.last_task == "No task", runner.last_task
        assert modes == ["OFFBOARD", "AUTO.LAND"] and arms == [True], (modes, arms)
        assert len(landed_from) == 1 and math.dist(landed_from[0], POINTS[-1]) < 1e-4, landed_from
        assert not state.armed and any(targets) and not targets[-1]
        points = route()
        assert len(points) == len(POINTS) and all(
            p and math.dist(p, goal) < 1e-4 for p, goal in zip(points, POINTS)), points
        print("Show CSV arm, climb, two waypoints and confirmed landing passed", points, flush=True)

        # Begin a new run at the original start location after a fresh ground window.
        outputs.clear()
        targets.clear()
        actual = POINTS[0]
        spin_for(node, 2.6)
        assert show.height_session()
        start()
        spin_until(node, lambda: state.armed and math.dist(actual, POINTS[1]) < 1e-4,
                   "Second run never climbed")
        assert any(targets) and targets[-1]
        height.counter += 1
        offset = -4.582596
        spin_until(node, lambda: None in outputs and not targets[-1], "Missing brake or target invalidation")
        finish()
        assert (runner.cancelled and "Error fly #2" in runner.last_task
                and "set_position" in runner.last_task), runner.last_task
        deliver(create_action_message("resume"))
        spin_for(node, 2.2)  # Past the remaining route and scheduled landing.
        error = show.control.get_telemetry("navigate_target")
        assert error and error.connected and math.isnan(error.z)
        assert state.armed and state.mode == "OFFBOARD" and not targets[-1]
        assert modes == ["OFFBOARD", "AUTO.LAND", "OFFBOARD"] and arms == [True, True], (modes, arms)
        assert outputs.count(None) == 1 and outputs[-1] is None, outputs
        points = route()
        assert len(points) == 3 and all(
            p and math.dist(p, goal) < 1e-4 for p, goal in zip(points, POINTS[:2])), points
        print("Show reset cancelled remaining frames after one zero velocity", runner.last_task, flush=True)
    finally:
        runner.stop(close=True)
        show.control.stopping.set()
        runner.stop(wait=True)
        stop_component(server)


def main():
    isolated()
    if (os.environ.get("ROS_DOMAIN_ID") != "73" or os.uname().machine != "aarch64"
            or not Path("/.dockerenv").is_file() or not Path("/bench/test.sh").is_file()):
        raise RuntimeError("Requires the isolated ARM64 test container and dedicated Show domain")
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from clover_show.client import CloverShowNode

    rclpy.init(args=["--ros-args", "-r", "/mavros/state:=/show_mock/state",
                     "-r", "/mavros/cmd/arming:=/show_mock/cmd/arming",
                     "-r", "/mavros/set_mode:=/show_mock/set_mode"])
    node = rclpy.create_node("show_fixture")
    with TemporaryDirectory() as directory:
        config = Path(directory) / "client.ini"
        config.write_text("id = show_fixture\n[FLIGHT]\nframe_id = map\n[LED]\nuse = false\n"
                          "[BROADCAST]\nuse = false\n[TELEMETRY]\ntransmit = false\n", encoding="utf-8")
        with patch.object(CloverShowNode, "_git_version", return_value="isolated"):
            show = CloverShowNode(str(config))
        executor = SingleThreadedExecutor()
        executor.add_node(show)
        thread = threading.Thread(target=executor.spin, daemon=True)
        thread.start()
        try:
            check(node, show)
        finally:
            executor.shutdown()
            thread.join()
            show.destroy_node()
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()
