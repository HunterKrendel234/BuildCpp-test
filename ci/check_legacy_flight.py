"""Exercise legacy Python service contracts with generated types and in-memory clients."""

from collections import deque
from concurrent.futures import Future
from contextlib import ExitStack
import math
import socket
from unittest.mock import Mock, patch


def main():
    if not __debug__ or {name for _, name in socket.if_nameindex()} != {"lo"}:
        raise RuntimeError("Requires assertions and a loopback-only network namespace")

    import rclpy
    from rclpy.serialization import deserialize_message, serialize_message
    import rospy
    from clover import srv
    from clover_compat_runtime._runtime import _CompatRuntime
    from std_srvs.srv import Trigger

    types = {
        "get_telemetry": srv.GetTelemetry, "navigate": srv.Navigate,
        "navigate_global": srv.NavigateGlobal, "set_position": srv.SetPosition,
        "set_velocity": srv.SetVelocity, "set_attitude": srv.SetAttitude,
        "set_rates": srv.SetRates, "land": Trigger,
    }
    replies = deque()
    received = []
    clients = []

    def create_client(service_type, name, **_kwargs):
        assert name.startswith("/") and types[name[1:]] is service_type

        def respond(request):
            assert isinstance(request, service_type.Request)
            received.append((name, deserialize_message(serialize_message(request), service_type.Request)))
            response = replies.popleft()
            assert isinstance(response, service_type.Response)
            future = Future()
            future.set_result(deserialize_message(serialize_message(response), service_type.Response))
            return future

        client = Mock(service_is_ready=Mock(return_value=True), call_async=respond)
        clients.append(client)
        return client

    # Keep ServiceProxy and message conversion intact. No ROS context, node or
    # network transport is started, even if a future regression bypasses the fake.
    runtime = _CompatRuntime()
    node = Mock(spec=["create_client", "destroy_client"])
    node.create_client.side_effect = create_client
    with ExitStack() as stack:
        stack.enter_context(patch.object(rclpy, "init", side_effect=AssertionError("Unexpected ROS init")))
        stack.enter_context(patch.object(rospy, "RUNTIME", runtime))
        stack.enter_context(patch.object(runtime, "ensure_node", return_value=node))
        proxies = {}
        for name, service_type in types.items():
            proxy = rospy.ServiceProxy(name, service_type)
            assert proxy.resolved_name == "/" + name and proxy._client is clients[-1]
            stack.callback(proxy.close)
            proxies[name] = proxy
        assert len(clients) == len(types) and not received

        # Omitted fields must retain the generated request defaults.
        replies.append(srv.Navigate.Response(success=True))
        assert proxies["navigate"](frame_id="body", y=-3, z=2, x=4, auto_arm=True).success
        request = received[-1][1]
        assert (request.frame_id, request.x, request.y, request.z) == ("body", 4.0, -3.0, 2.0)
        assert request.auto_arm and request.yaw == 0.0 and request.speed == 0.0

        # Marker zero must survive as a literal frame name. A rejection is a
        # response, and must not trigger polling, retry or implicit fallback.
        for frame in ("aruco_0", "aruco_map"):
            before = len(received)
            replies.append(srv.Navigate.Response(success=False, message="synthetic refusal"))
            response = proxies["navigate"](frame_id=frame, z=0.25, x=-2, y=3)
            assert not response.success and response.message == "synthetic refusal"
            assert len(received) == before + 1 and received[-1][0] == "/navigate"
            request = received[-1][1]
            assert request.frame_id == frame and not request.auto_arm
            assert (request.x, request.y, request.z) == (-2.0, 3.0, 0.25)

        # An explicit NaN is different from the omitted yaw above.
        replies.append(srv.Navigate.Response(success=True))
        response = proxies["navigate"](speed=0.75, frame_id="body", yaw=math.nan,
                                       z=-0.5, auto_arm=False, y=2, x=0)
        request = received[-1][1]
        assert response.success and math.isnan(request.yaw) and request.speed == 0.75
        assert request.frame_id == "body" and not request.auto_arm
        for xyz in ((3.0, -4.0, 0.0), (0.0, 0.0, 0.125), (math.nan, 0.0, 0.0)):
            replies.append(srv.GetTelemetry.Response(frame_id="navigate_target", x=xyz[0], y=xyz[1], z=xyz[2]))
            sample = proxies["get_telemetry"](frame_id="navigate_target")
            assert received[-1][1].frame_id == sample.frame_id == "navigate_target"
            if math.isnan(xyz[0]):
                assert math.isnan(sample.x)
            else:
                assert (sample.x, sample.y, sample.z) == xyz

        replies.append(Trigger.Response(success=False, message="synthetic refusal"))
        result = proxies["land"]()
        assert not result.success and result.message == "synthetic refusal"
        assert received[-1][1] == Trigger.Request() and not replies
        assert [name for name, _ in received] == ["/navigate"] * 4 + ["/get_telemetry"] * 3 + ["/land"]

    assert node.destroy_client.call_count == len(clients)
    print("Legacy service contracts passed with eight in-memory clients and generated ROS messages.")


if __name__ == "__main__":
    main()
