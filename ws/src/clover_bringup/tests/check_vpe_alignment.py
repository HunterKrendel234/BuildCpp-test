"""Synthetic, loopback-only map alignment checks. No FCU or command services."""

from contextlib import ExitStack
import math
import socket
import sys

from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State
import rclpy
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data

from check_graph import component_container, spin_for, spin_until


def verify(node, cleanup, scenario):
    load = component_container(node, cleanup, "alignment_test")
    load("clover_core", "VpePublisherNode", {
        "offset_frame_id": "alignment_board", "output_topic": "/test/result",
        "force_init": False, "max_jump_m": 0.0 if scenario == "disabled" else 1.5,
    }, remaps=[
        "/mavros/state:=/test/state", "/mavros/local_position/pose:=/test/local",
        "/vpe_publisher/pose:=/test/visual",
    ])
    results = []
    out = node.create_subscription(PoseStamped, "/test/result", results.append, 10)
    state = node.create_publisher(State, "/test/state", 1)
    local = node.create_publisher(PoseStamped, "/test/local", qos_profile_sensor_data)
    visual = node.create_publisher(PoseStamped, "/test/visual", qos_profile_sensor_data)
    spin_until(node, lambda: out.get_publisher_count() and
               all(pub.get_subscription_count() for pub in (state, local, visual)),
               "Alignment test endpoints missing")
    spin_for(node, 0.15)
    heartbeat = State(connected=True, armed=False)
    heartbeat.header.stamp = node.get_clock().now().to_msg()
    state.publish(heartbeat)
    spin_for(node, 0.1)

    def sample(x, local_y, *, local_x=2.0, yaw=math.pi / 2, stale=False):
        stamp = node.get_clock().now() - Duration(seconds=0.01)
        if local_y is not None:
            p = PoseStamped()
            p.header.stamp = (stamp - Duration(seconds=0.045 if stale else 0.0)).to_msg()
            p.header.frame_id = "map"
            p.pose.position.x, p.pose.position.y = local_x, local_y
            p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            local.publish(p)
            spin_for(node, 0.03)
        board = PoseStamped()
        board.header.stamp = stamp.to_msg()
        board.pose.position.x = x
        board.pose.orientation.w = 1.0
        visual.publish(board)
        spin_for(node, 0.07)
        return board.header.stamp

    def accepted(count, stamp, y):
        spin_until(node, lambda: len(results) >= count, "Missing consistent alignment")
        assert len(results) == count and results[-1].header.stamp == stamp
        assert abs(results[-1].pose.position.x - 2.0) < 1e-6
        assert abs(results[-1].pose.position.y - y) < 1e-6

    sample(12.0, 3.0)
    assert not results
    if scenario == "anchors":
        sample(12.0, 4.0)
        assert not results, "VPE confirmed inconsistent local anchors"
        accepted(1, sample(12.1, 4.1), 4.1)
        return
    if scenario == "origin":
        # A small orientation change around the body on a large map is not
        # an offset jump. The two origin translations differ by over 0.5 m.
        accepted(1, sample(12.0, 3.0, yaw=math.pi / 2 + 0.06), 3.0)
        return
    accepted(1, sample(12.0, 3.0), 3.0)
    if scenario == "disabled":
        accepted(2, sample(12.9, None), 3.9)
        return
    if scenario == "unpaired":
        accepted(2, sample(12.0, None), 3.0)
        sample(12.85, 3.2)
        assert len(results) == 2, "VPE checked an adjacent step without its first anchor"
        accepted(3, sample(12.0, 3.2), 3.0)
        return
    # Existing drift masks a bad step if only absolute residuals are checked.
    accepted(2, sample(12.0, 3.2), 3.0)
    sample(12.85, 3.2)
    assert len(results) == 2, "VPE forwarded inconsistent relative motion"
    # Continuous rejections must not turn into a gap as the last good pose ages.
    for _ in range(4):
        sample(12.85, 3.2)
        assert len(results) == 2, "VPE forwarded repeated inconsistent motion"
    accepted(3, sample(12.0, 3.2), 3.0)
    sample(12.85, None)
    assert len(results) == 3, "VPE forwarded an unsupported step"
    sample(12.85, 4.05, stale=True)
    assert len(results) == 3, "VPE used stale evidence for a large step"
    accepted(4, sample(12.85, 4.05), 3.85)
    accepted(5, sample(12.90, None), 3.90)


if __name__ == "__main__":
    if not __debug__ or {name for _, name in socket.if_nameindex()} != {"lo"}:
        raise RuntimeError("Run only in a loopback-only container with assertions")
    if sys.argv[1:] not in (["anchors"], ["step"], ["origin"], ["disabled"], ["unpaired"]):
        raise SystemExit("Expected one alignment scenario")
    rclpy.init(args=[])
    with ExitStack() as stack:
        stack.callback(rclpy.try_shutdown)
        probe = rclpy.create_node("alignment_probe")
        stack.callback(probe.destroy_node)
        verify(probe, stack, sys.argv[1])
