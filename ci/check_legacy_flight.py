"""Exercise legacy Python service contracts with generated types and in-memory clients."""

from collections import deque
from concurrent.futures import Future
from contextlib import ExitStack, redirect_stderr, redirect_stdout
import hashlib
import io
import math
from pathlib import Path
import socket
from unittest.mock import Mock, patch


EXAMPLES = {
    "flight.py": "309fd36f8472d55a5b9176d124c27cf690775556eae1c2b31cce496c9f2cf67d",
    "flight_marker.py": "f00e4725799a8dba6c8888123e11a7e509b88aa84b34d66d664a43df0b27e4eb",
    "navigate_wait.py": "a9ac34628f285ceb73d55b69bfe53a9fd53e6ff068820a85952c5ee40f7e6390",
}


class ClockLimit(Exception):
    """Only the fake clock can end the persistently unavailable sample case."""


def checked_program(filename):
    path = Path("/src/examples024") / filename
    if path.is_symlink() or not path.is_file():
        raise ValueError("Missing example")
    data = path.read_bytes()
    if hashlib.sha256(data).hexdigest() != EXAMPLES[filename]:
        raise ValueError("Unexpected example digest")
    # Compile precisely the bytes just checked, without opening the path again.
    return compile(data, "<verified-example>", "exec", dont_inherit=True)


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
    now_ms = 0
    stamps = []

    def create_client(service_type, name, **_kwargs):
        assert name.startswith("/") and types[name[1:]] is service_type

        def respond(request):
            assert isinstance(request, service_type.Request)
            stamps.append(now_ms)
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

    def replay(filename, schedule, delays, *, limit_ms=None):
        nonlocal now_ms
        now_ms = 0
        assert not replies
        received.clear()
        stamps.clear()
        clients.clear()
        node.reset_mock()
        namespace = {"__name__": "__main__"}
        waits = deque(delays)
        replies.extend(reply for _, _, reply in schedule)

        def sleep(seconds):
            nonlocal now_ms
            interval = waits.popleft()
            assert seconds == interval / 1000
            now_ms += interval
            if limit_ms is not None and now_ms >= limit_ms:
                raise ClockLimit

        limited = False
        with ExitStack() as stack:
            stack.enter_context(patch.object(rclpy, "init", side_effect=AssertionError("Unexpected ROS init")))
            stack.enter_context(patch.object(rospy, "RUNTIME", runtime))
            init = stack.enter_context(patch.object(runtime, "init_node", return_value=node))

            def fake_node():
                init.assert_called_once_with("flight", anonymous=False, disable_signals=False)
                return node

            stack.enter_context(patch.object(runtime, "ensure_node", side_effect=fake_node))
            stack.enter_context(patch.object(rospy, "sleep", side_effect=sleep))
            shutdown = stack.enter_context(patch.object(rospy, "is_shutdown", return_value=False))
            try:
                exec(checked_program(filename), namespace)
            except ClockLimit:
                limited = True
            finally:
                for value in namespace.values():
                    if isinstance(value, rospy.ServiceProxy):
                        value.close()
            assert shutdown.called
            assert [c.args[1] for c in node.create_client.call_args_list] == ["/" + name for name in types]
            assert node.destroy_client.call_count == len(types)
        assert limited == (limit_ms is not None)
        assert not waits and not replies and now_ms == sum(delays)
        assert stamps == [at for at, _, _ in schedule]
        assert [name for name, _ in received] == [name for _, name, _ in schedule]
        navigation = [req for name, req in received if name == "/navigate"]
        expected = [("body", 0.0, 0.0, 1.0, True)]
        if filename == "flight_marker.py":
            expected.extend([("aruco_0", 0.0, 0.0, 1.0, False), ("aruco_map", 1.0, 1.0, 1.0, False)])
        elif not limited:
            expected.append(("body", 1.0, 0.0, 0.0, False))
        assert [(r.frame_id, r.x, r.y, r.z, r.auto_arm) for r in navigation] == expected
        for request in navigation:
            if filename == "navigate_wait.py":
                assert math.isnan(request.yaw) and request.speed == 0.5
            else:
                assert request.yaw == request.speed == 0.0
        for name, request in received:
            if name == "/get_telemetry":
                assert request.frame_id == "navigate_target"
            elif name == "/land":
                assert request == Trigger.Request()

    # Times are integer milliseconds on the fake clock. These finite traces
    # describe what the old scripts actually do, including ignored failures.
    def nav(at, success=True):
        return at, "/navigate", srv.Navigate.Response(success=success)

    def sample(at, x, y=0.0, z=0.0):
        return at, "/get_telemetry", srv.GetTelemetry.Response(frame_id="navigate_target", x=x, y=y, z=z)

    def end(at):
        return at, "/land", Trigger.Response(success=True)

    cases = [
        ("flight.py", [nav(0), nav(5000), end(10000)], [5000] * 2, None),
        ("flight.py", [nav(0, False), nav(5000), end(10000)], [5000] * 2, None),
        ("flight_marker.py", [nav(0), nav(5000), nav(10000), end(15000)], [5000] * 3, None),
        ("flight_marker.py", [nav(0), nav(5000, False), nav(10000), end(15000)], [5000] * 3, None),
        ("navigate_wait.py", [
            nav(0), sample(0, 0.0, 0.0, -0.5), sample(200, math.nan), sample(400, 0.125),
            nav(400), sample(400, 0.15, 0.15), sample(600, 0.0, 0.125), end(600),
        ], [200] * 3, None),
        ("navigate_wait.py", [nav(0, False), nav(0), sample(0, 0.0), end(0)], [], None),
        ("navigate_wait.py", [nav(0), sample(0, math.nan), sample(200, math.nan),
                              sample(400, math.nan)], [200] * 3, 600),
    ]
    for index, (filename, schedule, delays, limit) in enumerate(cases, 1):
        try:
            with redirect_stdout(io.StringIO()), redirect_stderr(io.StringIO()):
                replay(filename, schedule, delays, limit_ms=limit)
        except BaseException as exc:
            # Never include example text, replies, exception messages or traceback frames.
            raise SystemExit(f"Verified example case {index} failed ({type(exc).__name__})") from None
    print("Three verified v0.24 examples passed seven bounded in-memory scenarios.")


if __name__ == "__main__":
    main()
