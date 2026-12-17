"""CI only. Installed range driver and simple_offboard against a host PX4 vertical plant."""
from contextlib import ExitStack
import math
import os
from pathlib import Path
import runpy
import struct
import subprocess
import sys
from tempfile import TemporaryDirectory
import time
from types import SimpleNamespace
from unittest.mock import patch

sys.path.insert(0, "/src/ws/src/clover_bringup/tests")
sys.path.insert(0, "/ci")
from check_takeoff_plant import Plant, Sensor, distance_packet, odometry, signal_for

DOMAINS = {"hold": "75", "example": "76", "show": "77", "baseline": "78", "wire": "79"}
FC = "/takeoff_mock/"
RANGE = "/rangefinder/range"


def xyz(p):
    return p.x, p.y, p.z


def isolation(case):
    from height_fixture import isolated
    isolated()
    if (case not in DOMAINS or os.getenv("ROS_DOMAIN_ID") != DOMAINS[case]
            or os.uname().machine != "aarch64" or not Path("/.dockerenv").is_file()
            or not Path("/bench/test.sh").is_file() or not Path("/bench-bin/plant").is_file()):
        raise RuntimeError("Requires the network-isolated ARM64 test container and dedicated domain")


class Rig:
    def __init__(self, executor, node, sensor, plant, enabled, link=None):
        from clover_msgs.msg import NavTarget
        from clover_msgs.srv import Navigate
        from geometry_msgs.msg import PoseStamped
        from mavros_msgs.msg import Mavlink, PositionTarget, State
        from mavros_msgs.srv import CommandBool, SetMode
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Range
        from std_srvs.srv import Trigger
        from tf2_ros import TransformBroadcaster

        self.node, self.executor = node, executor
        self.sensor, self.plant, self.enabled = sensor, plant, enabled
        self.link = link
        self.state = State(connected=True, armed=False, mode="STABILIZED", system_status=3)
        self.heart = node.create_publisher(State, FC + "state", 10)
        self.pose = node.create_publisher(PoseStamped, FC + "local_position/pose", 10)
        self.source = node.create_publisher(Mavlink, "/uas1/mavlink_source", 50)
        self.tf = TransformBroadcaster(node)
        self.modes, self.arms, self.outputs, self.targets = [], [], [], []
        self.ekf, self.primary, self.ground, self.target_times = [], [], [], []
        self.xy = (0., 0.)
        self.goal_xy, self.command, self.last_command = None, "H", None
        self.landed_from = None
        self.start = None
        self.server = None
        node.create_service(SetMode, FC + "set_mode", self.mode)
        node.create_service(CommandBool, FC + "cmd/arming", self.arm)
        raw = "/mavros/setpoint_raw/local" if link else FC + "setpoint_raw/local"
        node.create_subscription(PositionTarget, raw, self.setpoint, 50)
        node.create_subscription(NavTarget, "/simple_offboard/target", self.target, 10)
        node.create_subscription(Range, RANGE, self.primary.append, qos_profile_sensor_data)
        node.create_subscription(Range, RANGE + "/ground", self.ground.append, qos_profile_sensor_data)
        node.create_subscription(Range, RANGE + "/ekf", self.echo, qos_profile_sensor_data)
        self.ready = node.create_client(Trigger, "/simple_offboard/height_ready")
        self.nav = node.create_client(Navigate, "/navigate")
        self.land = node.create_client(Trigger, "/land")

    @property
    def row(self):
        return self.plant.rows[-1]

    def heartbeat(self):
        self.state.header.stamp = self.node.get_clock().now().to_msg()
        self.heart.publish(self.state)

    def mode(self, request, response):
        assert request.custom_mode in ("OFFBOARD", "AUTO.LAND"), request
        self.state.mode = request.custom_mode
        self.modes.append(self.state.mode)
        if self.state.mode == "AUTO.LAND":
            self.landed_from = (*self.xy, self.row.rise)
        self.heartbeat()
        response.mode_sent = True
        return response

    def arm(self, request, response):
        assert self.state.mode == "OFFBOARD" and request.value and not self.state.armed
        self.arms.append(request.value)
        self.start = self.row
        self.state.armed, self.state.system_status = True, 4
        self.heartbeat()
        response.success = True
        return response

    def setpoint(self, msg):
        xy, command = signal_for(msg)
        if self.link:
            self.link.ros_controls.append((xy, msg.velocity.z, msg.type_mask))
            return
        self.receive_command(xy, command, msg.type_mask)

    def receive_command(self, xy, command, mask):
        self.goal_xy, self.command = xy, command
        self.last_command = self.row.ms
        self.outputs.append((self.row.ms, self.row.rise, xy, command, mask))

    def target(self, msg):
        self.targets.append(msg)
        self.target_times.append(self.row.ms)

    def wire(self, stamp, msgid, data):
        from mavros_msgs.msg import Mavlink
        msg = Mavlink(magic=253, framing_status=Mavlink.FRAMING_OK, sysid=1, compid=1,
                      msgid=msgid, len=len(data))
        msg.header.frame_id, msg.header.stamp = "ep:1000", stamp
        msg.payload64 = list(struct.unpack(f"<{(len(data)+7)//8}Q", data + bytes(-len(data) % 8)))
        self.source.publish(msg)

    def echo(self, msg):
        # The host estimator uses its own synthetic input. Require one-to-one
        # agreement with the actual driver before emitting each modeled echo.
        assert self.enabled and len(self.ekf) < len(self.sensor.issued)
        row = self.sensor.issued[len(self.ekf)]
        self.ekf.append(msg)
        if self.link:
            assert round(msg.range * 1000) == row.mm
            return
        data = distance_packet(row, msg)
        self.wire(self.node.get_clock().now().to_msg(), 132, data)

    def update(self):
        from geometry_msgs.msg import PoseStamped, TransformStamped
        if self.link:
            self.link.poll(self)
        old = self.xy
        for _ in range(2):
            command = "H"
            if self.state.armed and self.state.mode == "OFFBOARD":
                assert self.last_command is not None and self.row.ms - self.last_command < 500, self.outputs[-3:]
                command = self.command
                # Ideal horizontal follower, limited independently of Z.
                if self.goal_xy is not None:
                    ratio = min(1., .01 / max(1e-9, math.dist(self.xy, self.goal_xy)))
                    self.xy = tuple(p + ratio*(g-p) for p, g in zip(self.xy, self.goal_xy))
            elif self.state.armed and self.state.mode == "AUTO.LAND":
                command = "V -0.3"
            row = self.link.step(self, command) if self.link else self.plant.step(command)
            if self.state.armed and self.state.mode == "AUTO.LAND" and not row.air:
                self.state.armed, self.state.system_status = False, 3
                self.heartbeat()
            self.sensor.poll(row)
        stamp = self.node.get_clock().now().to_msg()
        velocity = tuple((p - q) / .02 for p, q in zip(self.xy, old))
        self.wire(stamp, 331, odometry(row, self.xy, velocity))
        msg = PoseStamped()
        msg.header.frame_id, msg.header.stamp = "map", stamp
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = *self.xy, row.z
        msg.pose.orientation.w = 1.
        self.pose.publish(msg)
        transform = TransformStamped()
        transform.header, transform.child_frame_id = msg.header, "base_link"
        shift = transform.transform.translation
        shift.x, shift.y, shift.z = *self.xy, row.z
        transform.transform.rotation.w = 1.
        self.tf.sendTransform(transform)

    def wait(self, condition, why, timeout=6.):
        end = time.monotonic() + timeout
        while not condition():
            assert self.server.poll() is None, "simple_offboard exited"
            assert time.monotonic() < end, (why, self.row, self.outputs[-3:])
            self.executor.spin_once(timeout_sec=.02)

    def advance(self, ms):
        until = self.row.ms + ms
        self.wait(lambda: self.row.ms >= until, "plant did not advance", 3. + .002*ms)

    def call(self, client, **kwargs):
        future = client.call_async(client.srv_type.Request(**kwargs))
        self.wait(future.done, client.srv_name, 15.)
        return future.result()

    def body(self, z, start=False):
        result = self.call(self.nav, x=0., y=0., z=z, speed=.5, yaw=0., frame_id="body", auto_arm=start)
        assert result.success == self.enabled, result.message
        return result

    def prepare(self):
        driver = self.sensor.driver
        self.wait(lambda: self.ready.service_is_ready() and self.nav.service_is_ready()
                  and self.land.service_is_ready() and self.heart.get_subscription_count()
                  and self.pose.get_subscription_count() and self.source.get_subscription_count()
                  and driver._ground_publisher.get_subscription_count()
                  and driver._publisher.get_subscription_count()
                  and (not self.link or self.link.ready(self))
                  and (not self.enabled or driver._ekf_publisher.get_subscription_count() >= 2),
                  "Missing takeoff test endpoints", 15.)
        self.node.create_timer(.1, self.heartbeat)
        self.node.create_timer(.02, self.update)
        self.advance(4500 if self.link else 3200)
        status = self.call(self.ready)
        assert self.ground and not self.primary and not self.arms and not self.modes
        assert status.success == self.enabled, (status.message, self.row)
        if self.enabled:
            assert len(self.ekf) >= 30 and abs(self.row.z-.1) <= .04, self.row
        if self.link:
            assert self.row.rng and not self.row.baro and self.link.confirmed >= 40, self.row
        print("Running ground", self.row, "ready", status.success, status.message, flush=True)

    def check_landing(self):
        self.wait(lambda: self.landed_from is not None and not self.state.armed, "landing", 8.)
        self.advance(200)
        assert self.row.rise == 0. and self.arms == [True] and self.modes == ["OFFBOARD", "AUTO.LAND"]
        assert any(t.active for t in self.targets) and not self.targets[-1].active
        assert self.primary and self.ground and self.ekf
        # Compare actual Range messages including original timestamps. Allow
        # only a still-in-flight sample at the end of the executor drain.
        def key(msg):
            return msg.header.stamp.sec, msg.header.stamp.nanosec, msg.range
        originals = {key(msg) for msg in self.primary + self.ground}
        assert all(key(msg) in originals for msg in self.ekf[:-1])
        assert 0 <= len(self.sensor.issued) - len(self.ekf) <= 1
        assert all(msg.range < .05 for msg in self.ground)
        assert all(msg.range >= .05 for msg in self.primary)
        if self.link:
            self.link.verify(self)
        # Inspect the first subscriber callback after each changed odometry
        # observation. These times don't represent internal PX4 scheduling.
        history = self.plant.rows
        transitions = []
        for before, after in zip(history, history[1:]):
            if before.counter != after.counter:
                first = next((o for o in self.outputs if o[0] >= after.ms), None)
                transitions.append((after.ms, before.counter, after.counter,
                                    round(after.z - before.z, 5), first[3:] if first else None))
        print("Running plant transitions (ms, old, new, dz, next output)", transitions, flush=True)
        print("Running landing from", self.landed_from, "peak", max(r.rise for r in self.plant.rows),
              "outputs", len(self.outputs), "masks", sorted({hex(o[-1]) for o in self.outputs}),
              "driver samples", len(self.ekf), flush=True)


def hold(rig):
    rig.body(.1, True)
    rig.wait(lambda: abs(rig.row.rise-.10) <= .02 and abs(rig.row.speed) <= .025,
             "first +10 cm did not settle", 12.)
    start = len(rig.plant.rows) - 1
    rig.advance(6000)
    plateau = rig.plant.rows[start:]
    bounds = min(r.rise for r in plateau), max(r.rise for r in plateau)
    print("Running physical six-second hold", bounds, "last", rig.row, flush=True)
    assert plateau[-1].ms - plateau[0].ms >= 6000
    assert bounds[0] >= .06 and bounds[1] <= .14, bounds
    if rig.link:
        assert rig.start and not any(r.air for r in rig.plant.rows if r.ms <= rig.start.ms + 1000)
        assert any(r.baro for r in plateau) and rig.row.counter != rig.start.counter
    assert rig.state.mode == "OFFBOARD" and rig.state.armed and rig.targets[-1].active
    rig.body(.5)
    rig.wait(lambda: abs(rig.row.rise-.60) <= .05 and abs(rig.row.speed) <= .05,
             "second climb did not settle", 10.)
    if not rig.link:
        # A horizontal navigate_target step must retain the old *goal*,
        # even though EKF local Z has changed relative to the floor.
        result = rig.call(rig.nav, x=.25, y=0., z=0., speed=.5, yaw=0.,
                          frame_id="navigate_target", auto_arm=False)
        assert result.success, result.message
        rig.advance(4000)
        assert math.dist(rig.xy, (.25, 0.)) < .02 and abs(rig.row.rise-.60) <= .04, rig.row
        print("Running relative target held altitude", rig.xy, rig.row.rise, flush=True)
    assert max(r.rise for r in rig.plant.rows) <= .70
    if not rig.link:
        # A long XY leg must not starve the vertical feedback loop.
        # The previous fixed split would limit VZ to 0.0742 m/s.
        start = len(rig.outputs)
        result = rig.call(rig.nav, x=1., y=0., z=.15, speed=.5, yaw=0.,
                          frame_id="navigate_target", auto_arm=False)
        assert result.success, result.message
        rig.advance(5000)
        climb = [float(cmd.split()[1]) for _, _, xy, cmd, _ in rig.outputs[start:]
                 if xy is not None and .25 < xy[0] < .45]
        assert climb and max(climb) > .10, climb
        assert math.dist(rig.xy, (1.25, 0.)) < .02 and abs(rig.row.rise-.75) < .04, rig.row
        assert max(r.rise for r in rig.plant.rows) < .83
        print("Running diagonal", rig.xy, rig.row.rise, "early VZ", max(climb), flush=True)
    if rig.link:
        assert rig.row.rng and rig.row.z_resets > plateau[-1].z_resets
        assert any(command == "V 0.0" and mask == 0xDC7 for _, _, _, command, mask in rig.outputs)
    assert rig.call(rig.land).success


def example(rig):
    from check_legacy_flight import checked_program
    from check_graph import stop_component
    name = "navigate_wait.py"
    checked_program(name)
    proc = subprocess.Popen([sys.executable, "-B", "-c",
                             "import sys; sys.path.insert(0,'/ci'); "
                             "from check_legacy_flight import checked_program; "
                             "exec(checked_program(sys.argv.pop()))", name], start_new_session=True)
    try:
        rig.wait(lambda: proc.poll() is not None, "verified navigate_wait did not finish", 25.)
        assert proc.returncode == 0
        # The original script does not check the return value of navigate_wait.
        # Require both legs, measured motion, and the actual landing transition.
        assert rig.landed_from and math.dist(rig.landed_from[:2], (1., 0.)) <= .21, rig.landed_from
        assert .70 <= rig.landed_from[2] <= 1.15 and max(r.rise for r in rig.plant.rows) <= 1.2
        points = [xyz(t.position_in_map) for t in rig.targets if t.active and t.frame_id == "body"]
        assert any(abs(p[0]) < .01 for p in points) and any(abs(p[0]-1.) < .01 for p in points)
    finally:
        stop_component(proc)


def installed_plan(resources, entry):
    """Resolve the installed launch defaults. Keep the fixture in charge of process lifetime."""
    from ament_index_python.packages import get_package_share_directory
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument
    from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
    import yaml

    share = Path(get_package_share_directory("clover_bringup"))
    launch_dir = share / "launch"
    ctx = LaunchContext()
    if entry != "clover.launch.py":
        wrapper = runpy.run_path(str(launch_dir / entry))["generate_launch_description"]()
        include, = wrapper.entities
        def resolve(value):
            return perform_substitutions(ctx, normalize_to_list_of_substitutions(value))
        for key, value in include.launch_arguments:
            ctx.launch_configurations[resolve(key)] = resolve(value)
    normal = runpy.run_path(str(launch_dir / "clover.launch.py"))
    for action in normal["generate_launch_description"]().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(ctx)
    assert Path(ctx.launch_configurations["config_file"]) == share / "config/clover.yaml"

    def record(*args, **kwargs):
        return SimpleNamespace(**kwargs)

    build = normal["_launch_camera"]
    # Capture launch outputs only. No replacement of any profile input.
    with patch.dict(build.__globals__, Node=record, IncludeLaunchDescription=record):
        actions = build(ctx)
    recorded = [a for a in actions if isinstance(a, SimpleNamespace)]
    mavros, = [dict(a.launch_arguments) for a in recorded if hasattr(a, "launch_arguments")]
    generated = Path(mavros["config_yaml"])
    if generated != share / "config/mavros_px4.yaml":
        assert generated.parent == Path("/tmp")
        resources.callback(generated.unlink, missing_ok=True)
    params = {"/" + a.name: {"ros__parameters": a.parameters[0]} for a in recorded
              if getattr(a, "name", "") in ("simple_offboard", "vl53l1x_node")}
    assert len(params) == 2
    directory = Path(resources.enter_context(TemporaryDirectory()))
    path = directory / "installed.yaml"
    path.write_text(yaml.safe_dump(params), encoding="utf-8")
    print("Running installed plan", entry, "profile", ctx.launch_configurations["profile"],
          "MAVROS", mavros["fcu_url"], flush=True)
    return str(path), mavros


def main(case, resources):
    isolation(case)
    import rclpy
    from ament_index_python.packages import get_package_prefix
    from rclpy.executors import SingleThreadedExecutor
    from clover_peripherals.vl53l1x_node import VL53L1XNode
    from check_graph import stop_component
    from check_profile_launch import virtual_usb

    enabled = case != "baseline"
    port = virtual_usb(resources)
    config, mavros = installed_plan(resources, "pixracer_test.launch.py" if enabled else "clover.launch.py")
    # Only the FCU feedback and service endpoints belong to the simulator.
    remaps = []
    for suffix in ("state", "cmd/arming", "set_mode", "local_position/pose"):
        remaps.extend(["-r", "/mavros/" + suffix + ":=" + FC + suffix])
    rclpy.init(args=["--ros-args", "--params-file", config, *remaps])
    executor = SingleThreadedExecutor()
    with patch.dict(sys.modules, {"VL53L1X": None}):
        driver = VL53L1XNode()
    assert driver._worker is None and driver.get_parameter("hardware_enabled").value is True
    assert driver.get_parameter("near_takeoff").value is enabled
    node = rclpy.create_node("takeoff_mock_fixture")
    executor.add_node(driver)
    executor.add_node(node)
    link = None
    if case == "wire":
        from check_takeoff_wire import Wire
        link = Wire(resources, port, mavros)
    else:
        remaps.extend(["-r", "/mavros/setpoint_raw/local:=" + FC + "setpoint_raw/local"])
    plant = Plant(external=link is not None)
    rig = Rig(executor, node, Sensor(driver), plant, enabled, link)
    exe = Path(get_package_prefix("clover_core")) / "lib/clover_core/simple_offboard"
    rig.server = subprocess.Popen([str(exe), "--ros-args", "--params-file", config, *remaps],
                                  start_new_session=True)
    try:
        rig.prepare()
        if case == "baseline":
            rejected = rig.body(.1, True)
            rig.advance(300)
            assert not rig.ekf and not rig.outputs and not rig.arms and not rig.modes and not rig.row.air
            assert "range" in rejected.message.lower(), rejected.message
            print("Running default gate rejected near-only request", rejected.message, flush=True)
        else:
            if case == "show":
                from check_takeoff_show import play
                play(rig)
            else:
                {"hold": hold, "wire": hold, "example": example}[case](rig)
            rig.check_landing()
        print("Running takeoff regression passed", case, flush=True)
    finally:
        stop_component(rig.server)
        plant.close()
        executor.shutdown()
        node.destroy_node()
        driver.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    with ExitStack() as cleanup:
        main(sys.argv[1], cleanup)
