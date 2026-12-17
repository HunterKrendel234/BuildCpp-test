"""Synthetic inputs for an isolated graph with no FCU, devices or external peers."""
import socket
import struct
import time

from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import Mavlink
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Range


def isolated():
    if not __debug__ or {n for _, n in socket.if_nameindex()} != {"lo"}:
        raise RuntimeError("Height tests require assertions and a loopback-only network namespace")


class HeightFixture:
    def __init__(self, node, mavros="mavros", z=1.0, publish_pose=True, manual=False):
        isolated()
        self.node = node
        self.z = z
        self.vz = 0.0
        self.counter = 0
        self.range = z
        self.echo = True
        self.odom = True
        self.primary = True
        self.pose = (node.create_publisher(PoseStamped, f"/{mavros}/local_position/pose",
                                           qos_profile_sensor_data) if publish_pose else None)
        self.source = node.create_publisher(Mavlink, "/uas1/mavlink_source", 50)
        self.sensor = node.create_publisher(Range, "/rangefinder/range", qos_profile_sensor_data)
        self.ground = node.create_publisher(Range, "/rangefinder/range/ground", qos_profile_sensor_data)
        self.timer = None if manual else node.create_timer(0.05, self.send)
        self.boot = time.monotonic_ns() // 1000 - 20_000_000

    def send(self, stamp=None):
        stamp = stamp or self.node.get_clock().now().to_msg()
        us = time.monotonic_ns() // 1000 - self.boot

        def wire(msgid, data):
            raw = Mavlink(magic=253, framing_status=Mavlink.FRAMING_OK, sysid=1, compid=1,
                          msgid=msgid, len=len(data))
            raw.header.frame_id = "ep:1000"
            raw.header.stamp = stamp
            raw.payload64 = list(struct.unpack(f"<{(len(data)+7)//8}Q", data + bytes(-len(data) % 8)))
            self.source.publish(raw)

        if self.odom:
            data = bytearray(232)
            struct.pack_into("<Q", data, 0, us)
            struct.pack_into("<ff", data, 16, -self.z, 1.0)
            struct.pack_into("<f", data, 44, -self.vz)
            struct.pack_into("<f", data, 104, 0.0025)
            struct.pack_into("<BBBB", data, 228, 1, 12, self.counter, 8)
            wire(331, data)
        if self.pose is not None:
            msg = PoseStamped()
            msg.header.frame_id = "map"
            msg.header.stamp = stamp
            msg.pose.position.z = self.z
            msg.pose.orientation.w = 1.0
            self.pose.publish(msg)
        if self.primary:
            near = self.range < 0.05
            sample = Range(radiation_type=Range.INFRARED, min_range=0.0,
                           max_range=0.05 if near else 4.0, range=float(self.range))
            sample.header.frame_id = "rangefinder"
            sample.header.stamp = stamp
            (self.ground if near else self.sensor).publish(sample)
        if self.echo:
            wire(132, struct.pack("<IHHHBBBB", us // 1000, 0, 400, round(self.range * 100), 0, 0, 25, 1))

    def close(self):
        if self.timer:
            self.node.destroy_timer(self.timer)
        for publisher in (self.pose, self.source, self.sensor, self.ground):
            if publisher is not None:
                self.node.destroy_publisher(publisher)
