"""Receive the installed MAVROS plugins' actual #132 and #84 on a private simulated USB link."""
from collections import deque
import math
import os
import struct
import subprocess


RAW_TOPIC = "/mavros/setpoint_raw/local"


def decode(frame):
    """Read one unsigned MAVLink 1 or 2 message, including trailing-zero truncation."""
    if len(frame) >= 12 and frame[0] == 253:
        assert frame[2] == 0
        start, msgid = 10, int.from_bytes(frame[7:10], "little")
    else:
        assert len(frame) >= 8 and frame[0] == 254
        start, msgid = 6, frame[5]
    assert len(frame) == start + frame[1] + 2
    if msgid not in (84, 132):
        return None, None
    crc = 0xffff
    for byte in frame[1:-2] + bytes([143 if msgid == 84 else 85]):
        b = byte ^ (crc & 0xff)
        b ^= (b << 4) & 0xff
        crc = (crc >> 8) ^ (b << 8) ^ (b << 3) ^ (b >> 4)
    assert crc == int.from_bytes(frame[-2:], "little"), ("UDP CRC", msgid)
    payload = frame[start:-2]
    if msgid == 132:
        assert 14 <= len(payload) <= 39
        _, lo, hi, cm, kind, sensor_id, orientation, covariance = struct.unpack_from("<IHHHBBBB", payload)
        assert (lo, hi, kind, sensor_id, orientation, covariance) == (5, 400, 0, 1, 25, 1)
        assert len(payload) < 39 or payload[38] == 0
        return msgid, (lo, hi, cm)

    _, *ned, mask, system, component, axes = struct.unpack("<I11fHBBB", payload)
    assert (system, component, axes) == (1, 1, 1)
    if mask == 0xDC7:
        assert ned[3:6] == [0., 0., 0.]
        return msgid, (None, 0., mask)
    assert mask in (0x9DC, 0x5DC) and ned[2] == 0., (mask, ned)
    assert math.isfinite(ned[0]) and math.isfinite(ned[1]) and abs(ned[5]) <= .5
    # ENU coordinates for the horizontal mock and Up velocity for the plant.
    return msgid, ((ned[1], ned[0]), -ned[5], mask)


class Wire:
    def __init__(self, resources, port, arguments):
        from check_graph import stop_component
        from height_fixture import isolated

        isolated()
        assert arguments["fcu_url"].startswith("serial:///dev/ttyACM0:")
        self.peer = port
        self.buffer = bytearray()
        # Forward the complete IncludeLaunchDescription, including plugin list,
        # subscriber configuration, FCU URL, target IDs and GCS settings.
        self.process = subprocess.Popen(
            ["ros2", "launch", "mavros", "node.launch",
             *(f"{key}:={value}" for key, value in arguments.items())], start_new_session=True)
        resources.callback(stop_component, self.process)
        self.ranges, self.controls, self.ros_controls = [], [], []
        self.pending = deque()
        self.confirmed = 0
        self.latest = None

    def ready(self, rig):
        assert self.process.poll() is None, "MAVROS exited"
        return (rig.sensor.driver._ekf_publisher.get_subscription_count() >= 3
                and rig.node.count_subscribers(RAW_TOPIC) >= 2)

    def poll(self, rig):
        assert self.process.poll() is None, "MAVROS exited"
        while True:
            try:
                chunk = os.read(self.peer, 4096)
            except BlockingIOError:
                break
            assert chunk, "serial port closed"
            self.buffer.extend(chunk)
        while len(self.buffer) >= 3:
            magic, length = self.buffer[:2]
            assert magic in (253, 254), (magic, length)
            size = length + (12 if magic == 253 else 8)
            if len(self.buffer) < size:
                return
            data = bytes(self.buffer[:size])
            del self.buffer[:size]
            msgid, value = decode(data)
            if msgid == 132:
                self.ranges.append(value)
                self.pending.append(value)
            elif msgid == 84:
                self.controls.append(value)
                xy, vz, mask = value
                rig.receive_command(xy, f"V {vz}", mask)

    def step(self, rig, command):
        """One external sample at most per step. No #132 input means no echo."""
        packet = self.pending.popleft() if self.pending else None
        if packet is not None:
            rig.plant.proc.stdin.write("R %d %d %d\n" % packet)
        if rig.state.armed and rig.state.mode == "OFFBOARD":
            # Distinguish a new MAVLink command from a held setpoint.
            if self.latest == len(self.controls):
                command = "C"
            self.latest = len(self.controls)
        row = rig.plant.step(command)
        if packet is not None:
            lo, hi, cm = packet
            assert row.wire == cm and row.echo == echo_cm_from_wire(cm), (row, packet)
            # Mirror PX4's own single downward instance (id 0). Both limits
            # undergo the same float32 conversion as the physical distance.
            payload = struct.pack("<IHHHBBBB", row.ms, echo_cm_from_wire(lo),
                                  echo_cm_from_wire(hi), row.echo, 0, 0, 25, 1)
            rig.wire(rig.node.get_clock().now().to_msg(), 132, payload)
            self.confirmed += 1
        return row

    def verify(self, rig):
        # The ROS subscribers observe expected values only. Neither observer
        # can supply a plant input or synthesize a missing serial frame.
        assert not self.pending and len(self.ranges) == self.confirmed
        assert 0 <= len(rig.ekf) - self.confirmed <= 1
        for (_, _, cm), msg in zip(self.ranges, rig.ekf):
            assert cm == int(msg.range / .01)
        assert self.ranges[0] == (5, 400, 0) and max(p[2] for p in self.ranges) >= 50
        assert self.controls and len(self.controls) == len(self.ros_controls)
        for (xy, vz, mask), (point, expected, requested) in zip(self.controls, self.ros_controls):
            assert mask == requested and abs(vz-expected) < 1e-6
            assert (xy is None and point is None) or math.dist(xy, point) < 1e-6
        print("Running installed MAVROS virtual USB #132 and #84", self.confirmed, len(self.controls),
              "first #132 (min, max, current cm)", self.ranges[0], flush=True)


def echo_cm_from_wire(cm):
    def f32(v):
        return struct.unpack("<f", struct.pack("<f", v))[0]
    return int(f32(f32(cm * f32(.01)) * 100.))
