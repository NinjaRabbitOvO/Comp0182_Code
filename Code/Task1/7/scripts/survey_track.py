"""Record measured map-to-base TF and display the travelled route in RViz."""
import csv
import json
import math
import re

from geometry_msgs.msg import Point
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import TransformException
from visualization_msgs.msg import Marker
from map_history import MapJournal, journal_path


class SurveyTrack:
    def __init__(self, node):
        self.node = node
        self.stream = (node.out / "motion.csv").open("w", newline="", buffering=1)
        self.rows = csv.writer(self.stream)
        self.rows.writerow(["stamp_ns", "segment", "x_m", "y_m", "yaw_rad"])
        self.events = (node.out / "motion-events.jsonl").open("w", buffering=1)
        self.map_history = MapJournal(node.out/"map-history.jsonl")
        self.map_history.begin(node.get_clock().now().nanoseconds)
        self.mapping_source = None
        self.session_sub = node.create_subscription(
            String, "survey/map_session", self.on_session,
            QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.last_event = None
        self.next_sample = self.next_publish = 0
        self.previous = self.vertex = None
        self.segment = 0
        self.marker = Marker()
        self.marker.header.frame_id = "map"
        self.marker.ns = "travelled_path"
        self.marker.type = Marker.LINE_LIST
        self.marker.pose.orientation.w = 1.
        self.marker.scale.x = .032
        self.marker.color.r, self.marker.color.g = .10, .70
        self.marker.color.b, self.marker.color.a = 1., 1.
        self.publisher = node.create_publisher(
            Marker, "survey/track", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.event("exploring", {})

    def on_session(self, msg):
        if self.mapping_source is None and re.fullmatch(r"[a-f0-9]{32}", msg.data):
            self.mapping_source = journal_path(self.node.get_namespace().strip("/"),msg.data)

    def sample(self):
        now = self.node.get_clock().now().nanoseconds
        self.map_history.begin(now)
        if now < self.next_sample:
            return
        self.next_sample = now + 200_000_000
        try:
            tf = self.node.tf.lookup_transform("map", self.node.base, Time())
        except TransformException:
            return
        stamp = Time.from_msg(tf.header.stamp).nanoseconds
        if not stamp or abs(now-stamp) > 1_000_000_000:
            return
        p, q = tf.transform.translation, tf.transform.rotation
        xy = (p.x, p.y)
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        if self.previous:
            last_stamp, last_xy = self.previous
            if stamp <= last_stamp:
                return
            if stamp-last_stamp > 1_500_000_000 or math.dist(xy, last_xy) > .55:
                self.segment += 1
                self.vertex = None
        self.rows.writerow([stamp, self.segment, *xy, yaw])
        self.previous = (stamp, xy)
        if self.vertex is None:
            self.vertex = xy
        elif math.dist(self.vertex, xy) >= .035:
            for x, y in (self.vertex, xy):
                self.marker.points.append(Point(x=x, y=y, z=.045))
            self.vertex = xy
            if now >= self.next_publish:
                self.publisher.publish(self.marker)
                self.next_publish = now + 1_000_000_000

    def event(self, state, extra):
        rooms = {name: {"xy": r["views"][-1], "fruit": r.get("fruit")}
                 for name, r in self.node.rooms.items() if r["views"]}
        event = dict(state=state, rooms=rooms, target=self.node.target,
                     target_room=extra.get("target_room"))
        for item in ("reason","phase","room","pending_rooms","resumed_from"):
            if extra.get(item) is not None:
                event[item] = extra[item]
        if event != self.last_event:
            self.events.write(json.dumps(dict(stamp_ns=self.node.get_clock().now().nanoseconds,
                                              **event))+"\n")
            self.last_event = event

    def close(self):
        self.stream.close()
        self.events.close()
        self.map_history.close()
        self.publisher.publish(self.marker)
        if self.mapping_source and self.map_history.first_grid_ns:
            # Only import this active mapper's prefix. From the first locally
            # received grid onwards the recorder already owns its observations.
            if not self.mapping_source.is_file():
                self.node.get_logger().warn("Mapping history unavailable; replay starts with the survey")
                return
            dest = self.node.out/"map-before-survey.jsonl"
            with self.mapping_source.open() as source, dest.open("w") as prefix:
                for line in source:
                    if not line.endswith("\n") or json.loads(line)["stamp_ns"] >= self.map_history.first_grid_ns:
                        break
                    prefix.write(line)
