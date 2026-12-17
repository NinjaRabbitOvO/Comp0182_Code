"""SIM-only map-to-odom transforms from Gazebo model poses and measured odometry."""

import math
import subprocess
import threading
from collections import deque

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from tf2_ros import TransformBroadcaster

from scripts.sim_inputs import NAMES


def yaw(x, y, z, w):
    return math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))


def read_world(stream, poses):
    names = {n: k for k, n in NAMES.items()}
    key = block = None
    for line in stream:
        if line.startswith("  sec: "):
            sec = int(line.split()[1])
        elif line.startswith("  nsec: "):
            stamp = sec*10**9 + int(line.split()[1])
        elif line.startswith("  name: "):
            key = names.get(line.split('"')[1])
            pos, rot = {}, {}
        elif key:
            if line.startswith("  position {"):
                block = pos
            elif line.startswith("  orientation {"):
                block = rot
            elif line.startswith("    "):
                axis, value = line.strip().split(": ", 1)
                block[axis] = float(value)
                if axis == "w":
                    poses[key].append((stamp, pos["x"], pos["y"], yaw(**rot)))
                    key = None


class FieldTransforms(Node):
    def __init__(self):
        super().__init__("field_gazebo_tf", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.poses = {k: deque(maxlen=240) for k in NAMES}
        self.tf = TransformBroadcaster(self)
        self.source = subprocess.Popen(["stdbuf", "-oL", "gz", "topic", "-e",
                                        "/gazebo/lab7_field_320x300/pose/info"],
                                       stdout=subprocess.PIPE, text=True, stderr=subprocess.DEVNULL)
        threading.Thread(target=read_world, args=(self.source.stdout, self.poses), daemon=True).start()
        for k,n in NAMES.items():
            self.create_subscription(Odometry, f"/{n}/odom",
                                     lambda msg, key=k: self.align(key, msg), qos_profile_sensor_data)

    def align(self, key, msg):
        t = Time.from_msg(msg.header.stamp)
        samples = list(self.poses[key])
        if not samples:
            return
        stamp, wx, wy, heading = min(samples, key=lambda p: abs(p[0]-t.nanoseconds))
        if abs(stamp-t.nanoseconds) > 50_000_000:
            return
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        angle = heading-yaw(q.x,q.y,q.z,q.w)
        c, s = math.cos(angle), math.sin(angle)
        tf = TransformStamped()
        tf.header.frame_id, tf.child_frame_id = "map", msg.header.frame_id
        tf.header.stamp = (t+Duration(seconds=.075)).to_msg()
        tf.transform.translation.x = wx - c*p.x + s*p.y
        tf.transform.translation.y = wy - s*p.x - c*p.y
        tf.transform.rotation.z, tf.transform.rotation.w = math.sin(angle/2), math.cos(angle/2)
        self.tf.sendTransform(tf)


if __name__ == "__main__":
    rclpy.init()
    node = FieldTransforms()
    try:
        rclpy.spin(node)
    finally:
        node.source.terminate()
        node.source.wait(timeout=5)
        node.destroy_node()
        rclpy.try_shutdown()
