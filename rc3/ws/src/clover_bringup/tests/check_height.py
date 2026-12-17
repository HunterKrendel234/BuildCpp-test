"""Compare stock RC3 with the candidate in a loopback-only ROS namespace."""
import argparse
import math
from pathlib import Path
import subprocess

from ament_index_python.packages import get_package_prefix
from clover_msgs.msg import NavTarget
from clover_msgs.srv import GetTelemetry, Navigate, SetPosition
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State, PositionTarget
from mavros_msgs.srv import SetMode, CommandBool
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_srvs.srv import Trigger

from check_graph import spin_until, spin_for, stop_component
from height_fixture import HeightFixture, isolated


def exercise(node, stock):
    state = State(connected=True, armed=True, mode="OFFBOARD")
    publisher = node.create_publisher(State, "/height_test/state", 10)
    outputs, raw, targets, modes, arms = [], [], [], [], []
    node.create_subscription(PoseStamped, "/height_test/setpoint_position/local", outputs.append, 30)
    node.create_subscription(PositionTarget, "/height_test/setpoint_raw/local", raw.append, 30)
    node.create_subscription(NavTarget, "/simple_offboard/target", targets.append,
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def heartbeat():
        state.header.stamp = node.get_clock().now().to_msg()
        publisher.publish(state)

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

    node.create_service(SetMode, "/height_test/set_mode", mode)
    node.create_service(CommandBool, "/height_test/cmd/arming", arm)
    node.create_timer(0.1, heartbeat)
    fixture = HeightFixture(node, "height_test", 4.645)
    fixture.range = 0.08
    position = node.create_client(SetPosition, "/height_test/set_position")
    navigate = node.create_client(Navigate, "/height_test/navigate")
    telemetry = node.create_client(GetTelemetry, "/height_test/get_telemetry")
    ready = node.create_client(Trigger, "/simple_offboard/height_ready")
    for service in (position, navigate, telemetry) if stock else (position, navigate, telemetry, ready):
        assert service.wait_for_service(timeout_sec=5.0), service.srv_name

    def call(service, request):
        future = service.call_async(request)
        spin_until(node, future.done, service.srv_name)
        return future.result()

    def hold():
        return call(position, SetPosition.Request(z=4.472, yaw=0.0, frame_id="map"))

    def takeoff():
        return call(navigate, Navigate.Request(z=1.0, speed=0.5, frame_id="body", auto_arm=True))

    def stopped():
        spin_until(node, lambda: targets and not targets[-1].active, "Active target survived height fault")
        spin_for(node, 0.1)
        n = len(outputs), len(raw)
        spin_for(node, 0.25)
        assert n == (len(outputs), len(raw)), "Setpoints continued after cancellation"
        assert math.isnan(call(telemetry, GetTelemetry.Request(frame_id="navigate_target")).z)

    spin_until(node, publisher.get_subscription_count, "Missing mock state subscriber")
    spin_for(node, 0.6)
    result = hold()
    assert result.success, result.message
    spin_until(node, lambda: outputs and targets and targets[-1].active, "No hold")
    fixture.counter += 1
    fixture.z = 0.08
    if stock:
        spin_for(node, 0.15)
        outputs.clear()
        spin_for(node, 0.25)
        assert len(outputs) >= 2 and all(abs(p.pose.position.z - 4.472) < 1e-5 for p in outputs)
        assert targets[-1].active
        print("Stock RC3 reproduced repeated stale Z, synthetic vertical error 4.392 m", flush=True)
        return

    stopped()
    assert not hold().success and not takeoff().success
    assert not modes and not arms
    print("Candidate invalidated the old target and refused queued commands", flush=True)

    def ground():
        state.mode, state.armed = "POSCTL", False
        heartbeat()
        spin_for(node, 0.2)

    def start():
        spin_until(node, lambda: call(ready, Trigger.Request()).success, "No stable ground window")
        result = takeoff()
        assert result.success, result.message
        spin_until(node, lambda: targets[-1].active and outputs[-1].pose.position.z > 0.1,
                   "Healthy body navigation did not advance")
        assert abs(targets[-1].position_in_map.z - 1.08) < 1e-4

    ground()
    fixture.range, fixture.echo = 0.03, False
    spin_for(node, 0.5)
    assert not takeoff().success
    assert not call(position, SetPosition.Request(z=1.0, auto_arm=True)).success
    fixture.range = 0.08
    spin_for(node, 2.2)
    assert not takeoff().success and not arms and not modes
    fixture.echo = True
    start()
    assert modes == ["OFFBOARD"] and arms == [True]
    fixture.echo = False
    stopped()
    fixture.echo = True
    spin_for(node, 0.5)
    assert not hold().success and not targets[-1].active
    ground()
    start()
    state.mode = "POSCTL"
    heartbeat()
    stopped()
    count = len(raw)
    fixture.counter += 1
    fixture.z = 3.33
    spin_for(node, 0.4)
    assert len(raw) == count and modes == ["OFFBOARD"] * 2 and arms == [True] * 2
    print("Ground gate, loss, return, fresh restart and manual takeover passed", flush=True)


def main():
    isolated()
    parser = argparse.ArgumentParser()
    parser.add_argument("--stock", action="store_true")
    args = parser.parse_args()
    name = "stock_offboard" if args.stock else "simple_offboard"
    executable = Path(get_package_prefix("clover_core")) / "lib/clover_core" / name
    rclpy.init()
    node = rclpy.create_node("height_replay")
    child = subprocess.Popen([str(executable), "--ros-args", "-r", "__ns:=/height_test",
                              "-p", "mavros:=height_test"], start_new_session=True)
    try:
        exercise(node, args.stock)
    finally:
        stop_component(child)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
