"""Verify the installed launch entry points without launch arguments or ROS overrides.

The only FCU endpoint is an empty local pseudo-terminal in Docker's private /dev.
No actual device, measurement, service command or mission is supplied.
"""
from contextlib import ExitStack
import os
from pathlib import Path
import socket
import subprocess
import sys
import time

import yaml


DOMAINS = {"clover.launch.py": "80", "pixracer_test.launch.py": "81"}
BASE = "/rangefinder/range"


def isolation(entry):
    if (not __debug__ or entry not in DOMAINS or os.getenv("ROS_DOMAIN_ID") != DOMAINS[entry]
            or not Path("/.dockerenv").is_file() or os.uname().machine != "aarch64"
            or Path(__file__).resolve() != Path("/bench/check_profile_launch.py")
            or not Path("/bench-bin/plant").is_file()
            or {name for _, name in socket.if_nameindex()} != {"lo"}):
        raise RuntimeError("Only supported inside the network-isolated ARM64 bench")
    no_devices()


def no_devices():
    mounts = [row.split() for row in Path("/proc/self/mounts").read_text().splitlines()]
    assert [row[2] for row in mounts if row[1] == "/dev"] == ["tmpfs"]
    for pattern in ("ttyACM*", "ttyAMA*", "ttyUSB*", "i2c-*", "video*", "gpiochip*", "gpiomem*"):
        assert not list(Path("/dev").glob(pattern)), pattern

def virtual_usb(stack):
    # Private tmpfs, no existing serial links. Only the isolated ARM64 tests
    # can expose a PTY to the unchanged USB autodetection.
    assert __debug__ and Path("/.dockerenv").is_file() and os.uname().machine == "aarch64"
    assert Path(__file__).resolve() == Path("/bench/check_profile_launch.py")
    assert {name for _, name in socket.if_nameindex()} == {"lo"}
    no_devices()
    master, slave = os.openpty()
    stack.callback(os.close, master)
    stack.callback(os.close, slave)
    serial = Path("/dev/ttyACM0")
    serial.symlink_to(os.ttyname(slave))
    stack.callback(serial.unlink)
    os.set_blocking(master, False)
    return master


def check(node, launched, entry):
    import rclpy
    from rcl_interfaces.srv import GetParameters
    from rclpy.parameter import parameter_value_to_python

    def parameters(name, *keys):
        client = node.create_client(GetParameters, name + "/get_parameters")
        try:
            assert client.wait_for_service(timeout_sec=7.), name
            future = client.call_async(GetParameters.Request(names=list(keys)))
            rclpy.spin_until_future_complete(node, future, timeout_sec=4.)
            assert future.done(), name
            return [parameter_value_to_python(v) for v in future.result().values]
        finally:
            node.destroy_client(client)

    enabled = entry == "pixracer_test.launch.py"
    topic = BASE + "/ekf" if enabled else BASE
    deadline = time.monotonic() + 18.
    while True:
        assert launched.poll() is None, "launch exited"
        sources = {i.node_name for i in node.get_publishers_info_by_topic(topic)}
        subs = node.get_subscriptions_info_by_topic(topic)
        receivers = {i.node_name for i in subs}
        services = {name for name, _ in node.get_service_names_and_types()}
        router = next((name for name in ("/mavros_node", "/mavros/mavros_node", "/mavros")
                       if name + "/get_parameters" in services), None)
        if ("vl53l1x_node" in sources and {"simple_offboard", "distance_sensor"} <= receivers
                and router
                and node.count_publishers(BASE + "/ground") and node.count_publishers(BASE)
                and node.count_publishers("/mavros/distance_sensor/rangefinder")
                and node.count_subscribers("/mavros/setpoint_raw/local")):
            break
        assert time.monotonic() < deadline, (topic, sources, receivers, node.get_node_names_and_namespaces())
        rclpy.spin_once(node, timeout_sec=.05)
    assert parameters("/vl53l1x_node", "near_takeoff", "topic", "min_range", "max_range",
                      "frame_id", "hardware_enabled") == [enabled, BASE, 0., 4., "rangefinder", True]
    assert parameters("/simple_offboard", "near_takeoff", "range_topic",
                      "terrain_frame_mode") == [enabled, BASE, "range"]
    [url] = parameters(router, "fcu_url")
    assert url.startswith("serial:///dev/ttyACM0:"), url
    [sensor] = [i for i in subs if i.node_name == "distance_sensor"]
    plugin = sensor.node_namespace.rstrip("/") + "/" + sensor.node_name
    [config] = parameters(plugin, "config")
    links = yaml.safe_load(config)
    assert [k for k, v in links.items() if v.get("subscriber")] == [topic], links
    assert links[topic]["id"] == 1 and links[topic]["orientation"] == "PITCH_270"
    assert links[topic]["covariance"] == 1
    assert links["/mavros/distance_sensor/rangefinder"]["id"] == 0
    assert node.count_publishers(BASE + "/ekf") == int(enabled)
    if enabled:
        assert "led_node" not in node.get_node_names(), "the test profile must leave LEDs to clover-led"
    for name in (BASE, BASE + "/ekf", BASE + "/ground"):
        consumers = [i.node_name for i in node.get_subscriptions_info_by_topic(name)]
        assert consumers.count("distance_sensor") == int(name == topic), (name, consumers)
    assert launched.poll() is None
    print("Running installed launch passed", entry, router, plugin,
          "near_takeoff", enabled, "input", topic, "observed", sorted(receivers), flush=True)


def main(entry):
    isolation(entry)
    sys.path.insert(0, "/src/ws/src/clover_bringup/tests")
    import rclpy
    from check_graph import stop_component

    with ExitStack() as stack:
        # Let the normal USB autodetection see the simulated serial port.
        # symlink_to fails if any entry already exists. The PTY is never written.
        virtual_usb(stack)
        proc = subprocess.Popen(["ros2", "launch", "clover_bringup", entry], start_new_session=True)
        stack.callback(stop_component, proc)
        rclpy.init(args=[])
        stack.callback(rclpy.shutdown)
        node = rclpy.create_node("bench_profile_check")
        stack.callback(node.destroy_node)
        check(node, proc, entry)


if __name__ == "__main__":
    main(sys.argv[1])
