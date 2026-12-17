"""Local vertical plant protocol and simulated ST device. No hardware library or transport."""
import ctypes as ct
import math
import select
import struct
import subprocess
import time
from types import SimpleNamespace
from typing import NamedTuple


class Row(NamedTuple):
    ms: int
    z: float
    vz: float
    variance: float
    counter: int
    rise: float
    speed: float
    mm: int
    baro: int
    rng: int
    z_resets: int
    vz_resets: int
    air: int
    due: int
    status: int
    count: int
    wire: int
    echo: int

    @classmethod
    def parse(cls, line):
        values = line.split()
        assert len(values) == len(cls._fields), line
        row = cls(*(field(value) for field, value in zip(cls.__annotations__.values(), values)))
        assert all(map(math.isfinite, row)) and row.variance > 0, row
        assert row.due == int(row.ms % 100 == 0) and row.air == int(row.rise > 0), row
        return row


class Plant:
    """The host PX4 EKF and PositionControl advance by exactly 10 ms per line."""
    def __init__(self, external=False):
        protocol = "--external-ramp" if external else "--interactive"
        self.proc = subprocess.Popen(["/bench-bin/plant", protocol, "3000", "10"],
                                     stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                     text=True, bufsize=1, start_new_session=True)
        try:
            self.rows = [self.read()]
            first = self.rows[0]
            assert first.ms == 22000 and first.mm == 10 and first.rise == 0, first
            if external:
                assert first.wire == first.echo == -1 and not first.rng, first
        except BaseException:
            self.close()
            raise

    def read(self):
        if not select.select([self.proc.stdout], [], [], 5.0)[0]:
            raise TimeoutError("No row from isolated plant")
        return Row.parse(self.proc.stdout.readline())

    def step(self, command):
        self.proc.stdin.write(command + "\n")
        row = self.read()
        assert row.ms == self.rows[-1].ms + 10, row
        self.rows.append(row)
        return row

    def close(self):
        try:
            if self.proc.poll() is None:
                self.proc.stdin.write("Q\n")
                self.proc.wait(timeout=2.)
        except (BrokenPipeError, subprocess.TimeoutExpired):
            self.proc.kill()
            self.proc.wait()
        finally:
            self.proc.stdin.close()
            self.proc.stdout.close()


def signal_for(msg):
    # MAVROS receives ENU values in setpoint_raw/local. A zero in a masked
    # position field is not a request to return to the origin.
    mask, vz = msg.type_mask, msg.velocity.z
    assert msg.coordinate_frame == msg.FRAME_LOCAL_NED
    if mask == 0xDC7:
        assert (msg.velocity.x, msg.velocity.y, vz) == (0., 0., 0.)
        return None, "V 0"
    xy = (msg.position.x, msg.position.y)
    assert all(map(math.isfinite, xy))
    assert mask in (0x9DC, 0x5DC), f"Position Z must stay masked, got {mask:#x}"
    assert math.isfinite(vz) and abs(vz) <= .5, msg
    return xy, f"V {vz}"


def odometry(row, xy, velocity):
    # Level body facing East. MAVLink pose NED, velocity BODY_FRD, yaw ENU zero.
    data = bytearray(232)
    q = math.sqrt(.5)
    struct.pack_into("<Q10f", data, 0, row.ms * 1000, xy[1], xy[0], -row.z,
                     q, 0., 0., q, velocity[0], -velocity[1], -row.vz)
    for index, value in ((0, .008), (6, .008), (11, row.variance)):
        struct.pack_into("<f", data, 60 + 4 * index, value)
    struct.pack_into("<BBBB", data, 228, 1, 12, row.counter, 8)
    return data


class Sensor:
    """Exercise _STApi.read, native ready edges, quality gate, queue and ROS publisher."""
    def __init__(self, driver):
        from clover_peripherals.vl53l1x_node import _STApi, _RangingMeasurement
        assert driver._worker is None and driver._sensor is None
        self.driver = driver
        self.measurement = _RangingMeasurement
        self.api = _STApi.__new__(_STApi)
        self.api.GetMeasurementDataReady = self.ready
        self.api.GetRangingMeasurementData = self.data
        self.api.ClearInterruptAndStartMeasurement = self.clear
        self.pending = None
        self.device = SimpleNamespace(_dev=object())
        self.issued = []

    def ready(self, device, pointer):
        assert device is self.device._dev
        ct.cast(pointer, ct.POINTER(ct.c_uint8))[0] = int(self.pending is not None)
        return 0

    def data(self, device, pointer):
        assert device is self.device._dev and self.pending is not None
        sample = ct.cast(pointer, ct.POINTER(self.measurement)).contents
        sample.distance_mm, sample.range_status = self.pending.mm, self.pending.status
        # The model generates nominal signal and one constant autonomous
        # stream count. The ready low/high edge must be observed independently.
        sample.signal_mcps = 1 << 16
        sample.stream_count = self.pending.count
        return 0

    def clear(self, device):
        assert device is self.device._dev and self.pending is not None
        self.pending = None
        return 0

    def poll(self, row):
        assert self.pending is None
        self.pending = row if row.due else None
        self.driver._sensor = self.device
        try:
            result = self.driver._read_measurement(self.api)
        finally:
            self.driver._sensor = None
        assert self.pending is None and bool(result) == bool(row.due)
        if result is not None:
            self.issued.append(row)
            self.driver._queue_sample(time.monotonic(), *result)


def distance_packet(row, msg):
    from height_fixture import echo_cm
    assert msg.header.frame_id == "rangefinder" and msg.radiation_type == msg.INFRARED
    assert round(msg.range * 1000) == row.mm
    assert math.isclose(msg.min_range, .05, abs_tol=1e-7) and msg.max_range == 4.
    assert int(msg.range / .01) == row.wire and echo_cm(msg.range) == row.echo, (msg, row)
    # PX4's second float32 truncation also applies to the reported limits.
    lo, hi = echo_cm(msg.min_range), echo_cm(msg.max_range)
    assert (lo, hi) == (4, 400)
    return struct.pack("<IHHHBBBB", row.ms, lo, hi, row.echo, 0, 0, 25, 1)
