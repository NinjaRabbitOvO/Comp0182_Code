"""Run the local SIM frontier search; confirm the target from a stationary camera."""

import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time
from collections import deque

import rclpy
import yaml
from explore_lite_msgs.msg import ExploreStatus
from mission.marker_reader import _confirmed_marker, _fresh, observation_time_ns
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformException, TransformListener


class BlindSearch(Node):
    def __init__(self, robot, fruit, limit):
        super().__init__("sim_blind_search", namespace=robot, parameter_overrides=[
            Parameter("use_sim_time", value=True)])
        self.base = f"{robot}/base_footprint"
        self.fruit = fruit
        self.deadline = time.monotonic() + limit
        self.launch = None
        self.status = None
        self.frames = deque(maxlen=60)
        self.last_image = None
        self.last_stamp = 0
        self.still_since = None
        self.odom_received = 0.0
        self.odom_stamp = 0
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.control = self.create_publisher(Bool, "explore/resume", 10)
        self.create_subscription(String, "vision/observations", self.camera, 10)
        self.create_subscription(Odometry, "odom", self.motion, qos_profile_sensor_data)
        self.create_subscription(ExploreStatus, "explore/status", self.explore_status,
                                 QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def explore_status(self, msg):
        self.status = msg.status

    def camera(self, msg):
        item = json.loads(msg.data)
        now = observation_time_ns(item)
        if item.get("clock") != "ros_sim" or now is None:
            self.frames.clear()
            return
        item["clock_now_ns"] = max(now, self.get_clock().now().nanoseconds)
        if not _fresh(item, 1.0):
            self.frames.clear()
            return
        stamp = item["source_stamp_ns"]
        if stamp <= self.last_stamp:
            return
        self.last_stamp = stamp
        self.last_image = time.monotonic()
        self.frames.append(item)

    def motion(self, msg):
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        if stamp <= self.odom_stamp:
            return
        self.odom_stamp = stamp
        self.odom_received = time.monotonic()
        v = msg.twist.twist
        if math.hypot(v.linear.x, v.linear.y) < 0.015 and abs(v.angular.z) < 0.025:
            if self.still_since is None:
                self.still_since = self.odom_received
        else:
            self.still_since = None

    def stationary(self):
        return (self.still_since is not None and self.odom_received - self.still_since >= 0.25
                and time.monotonic() - self.odom_received < 0.5)

    def step(self):
        rclpy.spin_once(self, timeout_sec=0.08)
        if time.monotonic() >= self.deadline:
            raise TimeoutError("Search time limit reached")
        if self.last_image is not None and time.monotonic() - self.last_image > 3.0:
            raise RuntimeError("Camera has stopped supplying fresh simulation frames")
        if self.launch is not None and self.launch.poll() is not None:
            raise RuntimeError("Explore launch exited before target confirmation")

    def wait(self, predicate, seconds, reason):
        until = time.monotonic() + seconds
        while not predicate():
            self.step()
            if time.monotonic() > until:
                raise TimeoutError(reason)

    def visible(self):
        return bool(self.frames and self.frames[-1].get("labels") == [self.fruit]
                    and self.frames[-1].get("status") == "LIVE")

    def confirm(self):
        # Start the acceptance window after the last stationary odometry sample.
        after = max(self.odom_stamp, self.last_stamp, self.get_clock().now().nanoseconds)
        self.frames.clear()
        until = time.monotonic() + 2.5
        while time.monotonic() < until:
            self.step()
            if not self.stationary():
                return False
            if len(self.frames) < 3:
                continue
            frames = list(self.frames)[-3:]
            reading = _confirmed_marker(frames, after, 3, 1.0)
            if not reading or reading[1] != self.fruit:
                continue
            try:
                transform = self.tf.lookup_transform("map", self.base, Time())
            except TransformException:
                continue
            if abs(Time.from_msg(transform.header.stamp).nanoseconds - reading[2]) > 1_000_000_000:
                continue
            tr = transform.transform
            q = tr.rotation
            yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))
            stamps = [f["source_stamp_ns"] for f in frames]
            self.get_logger().info(f"FOUND {reading[1]} ID={reading[0]} frames_ns={stamps} "
                                   f"stationary map pose=({tr.translation.x:.3f}, "
                                   f"{tr.translation.y:.3f}, {yaw:.3f})")
            return True
        return False

    def search(self, robot):
        self.wait(lambda: self.frames and self.stationary(), 40, "Camera or stationary odometry unavailable")
        self.get_logger().info(f"Searching for {self.fruit}; initial camera labels={self.frames[-1]['labels']}")
        if self.visible() and self.confirm():
            return
        self.launch = subprocess.Popen([
            "ros2", "launch", "./exercises/explore_starter.launch.py",
            f"robot_name:={robot}", "use_sim_time:=true", "costmap_topic:=/global_costmap/costmap",
        ], start_new_session=True)
        self.wait(lambda: self.control.get_subscription_count() and self.status is not None,
                  45, "Explore did not become ready")
        while True:
            self.step()
            if self.visible():
                self.status = None
                self.control.publish(Bool(data=False))
                self.wait(lambda: self.status == ExploreStatus.EXPLORATION_PAUSED, 5, "Pause not acknowledged")
                self.still_since = None
                self.wait(self.stationary, 8, "Robot did not stop")
                if self.confirm():
                    return
                self.control.publish(Bool(data=True))
                self.wait(lambda: self.status == ExploreStatus.EXPLORATION_IN_PROGRESS, 5, "Resume not acknowledged")
            elif self.status == ExploreStatus.EXPLORATION_COMPLETE:
                raise RuntimeError("Reachable viewpoints exhausted before target confirmation")

    def close(self):
        if self.launch is not None and self.launch.poll() is None:
            if (rclpy.ok() and self.control.get_subscription_count()
                    and self.status not in (ExploreStatus.EXPLORATION_COMPLETE, ExploreStatus.EXPLORATION_PAUSED)):
                self.control.publish(Bool(data=False))
                until = time.monotonic() + 5
                while time.monotonic() < until and rclpy.ok():
                    rclpy.spin_once(self, timeout_sec=0.08)
                    if self.status == ExploreStatus.EXPLORATION_PAUSED and self.stationary():
                        break
            self.launch.send_signal(signal.SIGINT)
            try:
                self.launch.wait(timeout=12)
            except subprocess.TimeoutExpired:
                os.killpg(self.launch.pid, signal.SIGTERM)
                self.launch.wait(timeout=5)


def main():
    if os.environ.get("USE_SIM_TIME") != "true" or os.environ.get("ROS_LOCALHOST_ONLY") != "1":
        raise SystemExit("blind-search requires local simulation")
    fruit = os.environ.get("TARGET_FRUIT") or yaml.safe_load(Path("config/sim_mission.yaml").read_text())["target_fruit"]
    limit = float(os.environ.get("SEARCH_TIMEOUT", "240"))
    if not isinstance(fruit, str) or not fruit.strip() or not math.isfinite(limit) or limit <= 0:
        raise SystemExit("Set a target fruit and a positive finite SEARCH_TIMEOUT")
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    robot = os.environ["ROBOT_NAME"]
    node = BlindSearch(robot, fruit, limit)
    try:
        node.search(robot)
    except KeyboardInterrupt:
        return 130
    except (RuntimeError, TimeoutError) as exc:
        node.get_logger().error(str(exc))
        return 1
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
