"""Survey the fixed Lab 7 floor from an unknown start using fresh SLAM and camera data."""
import json
import math
import os
import sys
import time
from collections import Counter, defaultdict, deque
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
import rclpy
import yaml
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose, Spin
from nav2_msgs.msg import Costmap
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from survey_geometry import Floor, Grid, coverage_goal, forward_arc_clear, local_waypoint, marker_vector, rotation, turn_distances
from survey_measure import measure_entrance
from survey_geometry import doorway_pair, framing_pose
from survey_geometry import forward_turn_space, image_margin, measured_door_segment, parking_lanes, ray_through_door, rear_scan_clear, stable_wall_hits
from nav_settings import footprint_half_extents, load_nav_tuning


def setting(name, default=None):
    value = os.getenv(name)
    if not value and default is None:
        raise ValueError(f"Set {name} for the measured physical arena/camera (see SURVEY.md)")
    value = float(value or default)
    if not math.isfinite(value):
        raise ValueError(f"Invalid {name}")
    return value


class SurveyPaused(Exception):
    """Unwind motion before waiting for fresh inputs."""


class ReplanRoom(Exception):
    """The requested stationary rotation could not be executed here."""


def revisit_limit(room, confirmed):
    # A stable view through a measured aperture is stronger than an edge hint.
    return 4 if set(room.get("door_ids",()))-confirmed.keys() else 2


class Survey(Node):
    def __init__(self, robot, sim, target, floor, output, camera):
        super().__init__("room_survey", namespace=robot, parameter_overrides=[
            Parameter("use_sim_time", Parameter.Type.BOOL, sim)])
        self.target, self.floor, self.out, self.camera = target, floor, output, camera
        self.clock_name = "ros_sim" if sim else "ros_system"
        self.base = robot + "/base_footprint"
        self.odom_frame = robot + "/odom"
        tuning = load_nav_tuning(Path("config"),sim)
        self.half_extents = footprint_half_extents(tuning)
        self.turn_radius = math.hypot(*self.half_extents)
        self.footprint_width = 2*max(self.half_extents)
        self.centre_speed = min(.085, tuning["max_speed_mps"])
        self.centre_turn_rate = min(.50, tuning["max_turn_rate_radps"])
        self.turn_grid = None
        self.turn_stamp = 0
        self.approach_pub = self.create_publisher(Twist, "/cmd_vel_nav", 10)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.nav = ActionClient(self, NavigateToPose, "/navigate_to_pose")
        self.spin = ActionClient(self, Spin, "/spin")
        self.nav_failures = 0
        self.active = self.grid = self.fit = self.current = None
        self.sending = None
        self.goal_result = self.cancel_request = None
        self.next_cancel = 0.
        self.last_camera = self.last_odom = self.stamp = 0
        self.last_scan = self.odom_stamp = self.scan_stamp = 0
        self.paused = False
        self.room_in_progress = None
        self.still = None
        self.last_map = 0
        self.grid_stamp = None
        self.scale_witnesses = []
        self.doors = {}
        self.jambs_reference = {}
        self.observe_since = 0
        self.pending = deque(maxlen=80)
        self.rooms = {k: {"scanned": False, "views": []} for k in floor.rooms}
        self.fruit = {}
        self.angles = set()
        self.hits = defaultdict(list)
        self.phase = None
        self.sightings = {}
        self.scan_stats = None
        self.allow_reverse = os.getenv("SURVEY_ALLOW_REVERSE","0") == "1"
        self.rear_scan = None
        self.rear_odom = None
        self.create_subscription(LaserScan,"scan",self.on_laser,qos_profile_sensor_data)
        self.deadline = (time.monotonic() + setting("SURVEY_TIMEOUT")
                         if os.getenv("SURVEY_TIMEOUT") else math.inf)
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, "/map", self.on_map, map_qos)
        self.create_subscription(Costmap, "/local_costmap/costmap_raw", self.on_costmap, map_qos)
        self.create_subscription(Odometry, "odom", self.on_odom, qos_profile_sensor_data)
        self.markers = self.create_publisher(MarkerArray, "survey/rooms", map_qos)
        self.track = None
        if os.getenv("LAB7_RECORD_PATH") == "1":
            from survey_track import SurveyTrack
            self.track = SurveyTrack(self)
        self.create_subscription(String, "vision/observations", self.on_camera, 10)

    def on_map(self, msg):
        if msg.header.frame_id != "map" or abs(msg.info.origin.orientation.w) < .99999:
            raise RuntimeError("Expected an axis-aligned RTAB-Map grid in frame map")
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        if (self.grid_stamp is not None and stamp <= self.grid_stamp
                or abs(self.get_clock().now().nanoseconds-stamp) > 15e9):
            return
        p = msg.info.origin.position
        self.grid = Grid(np.array(msg.data).reshape(msg.info.height, msg.info.width),
                         [p.x,p.y], msg.info.resolution)
        self.last_map = time.monotonic()
        self.grid_stamp = stamp
        if self.track:
            self.track.map_history.record(msg,self.get_clock().now().nanoseconds)

    def on_odom(self, msg):
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        if stamp <= self.odom_stamp or abs(self.get_clock().now().nanoseconds-stamp) > 1e9:
            return
        self.odom_stamp = stamp
        v = msg.twist.twist
        now = time.monotonic()
        if now-self.last_odom > .5:
            self.still = None
        if math.hypot(v.linear.x,v.linear.y) < .018 and abs(v.angular.z) < .035:
            self.still = self.still or now
        else:
            self.still = None
        self.last_odom = now
        if self.allow_reverse and msg.header.frame_id==self.odom_frame and msg.child_frame_id==self.base:
            self.rear_odom = stamp,msg.pose.pose

    def on_laser(self, msg):
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        if stamp <= self.scan_stamp or not msg.ranges or abs(self.get_clock().now().nanoseconds-stamp)>1e9:
            return
        self.scan_stamp = stamp
        self.last_scan = time.monotonic()
        self.rear_scan = msg

    def on_costmap(self, msg):
        m = msg.metadata
        if msg.header.frame_id != self.odom_frame or abs(m.origin.orientation.w) < .99999:
            return
        data = np.asarray(msg.data, dtype=np.uint8).reshape(m.size_y, m.size_x)
        origin = np.array([m.origin.position.x, m.origin.position.y])
        self.turn_grid = (origin, m.resolution, data >= 254)
        self.turn_stamp = Time.from_msg(msg.header.stamp).nanoseconds

    def turning_clearance(self, points):
        """Conservative distance to lethal or unknown cells in the rolling odom map."""
        if self.turn_grid is None or abs(self.get_clock().now().nanoseconds-self.turn_stamp) > 2e9:
            return np.zeros(len(points))
        try:
            tr = self.tf.lookup_transform(self.odom_frame, "map", Time()).transform
        except TransformException:
            return np.zeros(len(points))
        q = tr.rotation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        odom_points = points @ rotation(yaw).T + [tr.translation.x,tr.translation.y]
        origin,res,blocked = self.turn_grid
        return turn_distances(odom_points,origin,res,blocked,self.turn_radius+.12)

    def pose(self, stamp=None):
        try:
            tf = self.tf.lookup_transform("map", self.base, Time(nanoseconds=stamp or 0))
        except TransformException:
            return None
        if not stamp and abs(self.get_clock().now().nanoseconds -
                             Time.from_msg(tf.header.stamp).nanoseconds) > 1.5e9:
            return None
        p,q = tf.transform.translation, tf.transform.rotation
        return np.array([p.x,p.y]), math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))

    def on_camera(self, msg):
        frame = json.loads(msg.data)
        stamp = frame.get("source_stamp_ns") or 0
        if (frame.get("clock") != self.clock_name or frame["status"] not in ("NO_MARKER","LIVE")
                or stamp <= self.stamp or abs(self.get_clock().now().nanoseconds-stamp) > 1e9):
            if self.phase:
                self.scan_stats["stale_or_duplicate"] += 1
            return
        if "marker_corners" not in frame:
            raise RuntimeError("Camera observations lack marker_corners; rebuild the Lab7 survey RViz plugin")
        self.stamp = stamp
        self.last_camera = time.monotonic()
        if self.current and not self.paused and stamp >= self.observe_since:
            self.pending.append(frame)

    def read_camera(self):
        while self.pending:
            f = self.pending[0]
            pose = self.pose(f["source_stamp_ns"])
            if pose is None and self.stamp-f["source_stamp_ns"] < 500000000:
                return
            self.pending.popleft()
            if pose is None:
                if self.phase:
                    self.scan_stats["missing_tf"] += 1
                continue
            point, yaw = pose
            door_view = self.phase in ("door", "door_refocus")
            inside = self.floor.interior(self.current, self.fit.to_floor(point))
            if not door_view and not inside:
                continue
            fov, offset, mount, side = self.camera
            camera_xy = point + rotation(yaw) @ offset
            if inside:
                self.angles.add(int(((yaw+mount) % math.tau) / math.tau * 16))
            stamp = f["source_stamp_ns"]
            if self.phase:
                stats = self.scan_stats
                if stats["last_ns"]:
                    stats["max_gap_ms"] = max(stats["max_gap_ms"],round((stamp-stats["last_ns"])/1e6))
                stats["last_ns"] = stamp
                if not stats["frames"]:
                    stats["first_ns"] = stamp
                    wall = self.grid.wall_in_view(camera_xy,yaw+mount)
                    if wall is not None:
                        dist = np.linalg.norm(wall-camera_xy)+.09
                        # Keep a border around the whole square on both image axes.
                        fx = f["image_width"]/(2*math.tan(fov/2))
                        need = side*fx/(.80*min(f["image_width"],f["image_height"]))
                        stats["wall_distance_m"] = round(float(dist),3)
                        stats["framing_distance_m"] = round(need,3)
                        if not door_view and dist<need:
                            self.tight_walls.append((float(dist/need),wall.copy()))
                stats["frames"] += 1
            for mid, label, corners in zip(f["ids"],f["labels"],f["marker_corners"]):
                if self.phase:
                    stats[f"id_{mid}"] += 1
                if not label:
                    # Visitors can carry other ArUco IDs through the arena.
                    # Only markers in the configured fruit key can direct a scan.
                    if self.phase:
                        stats["unassigned_id_ignored"] += 1
                    continue
                margin = image_margin(corners,f["image_width"],f["image_height"])
                if self.phase:
                    stats["min_edge_fraction"] = min(stats.get("min_edge_fraction",1.),round(margin,3))
                if margin < .035:
                    if self.phase:
                        stats["near_image_edge"] += 1
                        pixels = np.asarray(corners)
                        if pixels.shape==(4,2) and np.isfinite(pixels).all():
                            fx = f["image_width"]/(2*math.tan(fov/2))
                            correction = -math.atan2(pixels[:,0].mean()-(f["image_width"]-1)/2,fx)
                            if self.still and self.fruit.get(mid,self.current)==self.current:
                                self.edge_offsets[mid][stamp] = correction
                            if not door_view:
                                wall = self.grid.wall_in_view(camera_xy,yaw+mount+correction)
                                if wall is not None:
                                    self.tight_walls.append((0.,wall))
                    continue
                vec = marker_vector(corners,f["image_width"],f["image_height"],fov,side)
                if vec is None:
                    if self.phase:
                        stats["corner_pose_rejected"] += 1
                    continue
                delta = rotation(yaw+mount) @ vec
                bearing = math.atan2(delta[1],delta[0])
                inside_face = camera_xy+delta-0.09*delta/np.linalg.norm(delta)
                hit = self.grid.wall_in_view(camera_xy, bearing)
                if (hit is None or np.linalg.norm(hit-inside_face) > .16+.035*np.linalg.norm(vec)
                        or not self.floor.interior(self.current,self.fit.to_floor(inside_face),-.04)
                        or not self.floor.interior(self.current,self.fit.to_floor(hit),-.035)):
                    if self.phase:
                        stats["wall_or_room_mismatch"] += 1
                    continue
                if any(self.floor.interior(other,self.fit.to_floor(hit)) for other in self.rooms if other!=self.current):
                    if self.phase:
                        stats["ambiguous_room"] += 1
                    continue
                if door_view and not ray_through_door(camera_xy,inside_face,self.doors[self.current]["jambs_map_xy"]):
                    stats["outside_door_aperture"] += 1
                    continue
                self.sightings[(mid,label)] = camera_xy+delta
                if self.phase and self.still:
                    self.hits[(mid,label)].append((stamp,hit))

    def face(self, heading):
        delta = math.remainder(heading-self.robot()[1],math.tau)
        if abs(delta) < .04:
            return True
        goal = Spin.Goal()
        goal.target_yaw = delta
        goal.time_allowance.sec = 30
        return self.action(self.spin,goal,35)

    def look_at(self, point):
        position,yaw = self.robot()
        delta = point-position-rotation(yaw)@self.camera[1]
        return math.atan2(delta[1],delta[0])-self.camera[2]

    def observe(self, name, phase, heading):
        valid = self.settled_view(name,phase,heading)
        for mid,offsets in list(self.edge_offsets.items()):
            if len(offsets)<2 or any(key[0]==mid and stable_wall_hits(hits)
                                     for key,hits in self.hits.items()):
                continue
            hints = self.rooms[name].setdefault("edge_ids",[])
            if mid not in hints:
                hints.append(mid)
            if self.edge_tries[mid]>=2:
                continue
            correction = float(np.clip(np.median(list(offsets.values())),-.48,.48))
            # A vertically cropped square can be horizontally centred. Sample
            # one nearby heading before the existing stand-off recovery.
            if abs(correction)<.08:
                correction = .12 if self.edge_tries[mid]==0 else -.12
            self.edge_tries[mid] += 1
            self.get_logger().info(f"{name}: edge ID {mid}, refocusing {math.degrees(correction):+.1f} degrees from {phase}")
            self.settled_view(name,phase+"_refocus",self.robot()[1]+correction)
            break
        return valid

    def settled_view(self, name, phase, heading):
        position = self.robot()[0]
        while True:
            self.edge_offsets = defaultdict(dict)
            try:
                return self.observe_once(name, phase, heading)
            except SurveyPaused as error:
                self.wait_for_recovery(str(error), phase=phase)
                if np.linalg.norm(self.robot()[0]-position) > .08:
                    raise SurveyPaused(f"{name}: observation position changed; replan from the current pose")
                self.get_logger().info(f"Repeating {name} {phase} with new frames")

    def observe_once(self, name, phase, heading):
        """Only frames acquired after settling at this particular heading can vote."""
        if not self.face(heading):
            self.weak_view = True
            self.get_logger().warn(f"{name}: could not face {phase} observation heading")
            if phase.startswith("inside_") and phase != "inside_threshold" and not phase.endswith("_refocus"):
                raise ReplanRoom(f"{name}: turn blocked at {phase}")
            return
        end = time.monotonic()+4
        while not (self.still and self.last_odom-self.still >= .35):
            self.step()
            if time.monotonic() >= end:
                self.weak_view = True
                return
        self.pending.clear()
        self.observe_since = self.get_clock().now().nanoseconds
        self.phase = phase
        self.scan_stats = stats = Counter()
        self.hits.clear()
        xy,yaw = self.robot()
        record = dict(room=name,phase=phase,xy=xy.tolist(),yaw=yaw,stats=stats,stable_ids=[],walls={})
        end = time.monotonic()+5
        try:
            while time.monotonic()<end:
                self.step()
                if not self.still:
                    stats["moved"] += 1
                    return
                # Wait longer on an intermittent stream or when a candidate is present.
                span = (stats["last_ns"]-stats["first_ns"])*1e-9
                if stats["frames"]<3 or span < (2.0 if phase in ("door","door_refocus") else 1.0):
                    continue
                if not self.hits or all(stable_wall_hits(hits) for hits in self.hits.values()):
                    break
            for key,hits in self.hits.items():
                stable = stable_wall_hits(hits)
                if stable:
                    vote_phase = "door" if phase=="door_refocus" else phase
                    self.stable[key].append((vote_phase,xy.copy(),*stable))
                    record["stable_ids"].append(key[0])
                    record["walls"][key[0]]=dict(xy=stable[0].tolist(),stamps_ns=stable[1])
            if stats["frames"]>=3 and stats["last_ns"]-stats["first_ns"]>=.5e9:
                return True
        finally:
            if (stats["frames"]<3 or stats["last_ns"]-stats["first_ns"]<.5e9
                    or stats["near_image_edge"] or stats["missing_tf"]):
                self.weak_view = True
            self.phase = None
            self.pending.clear()
            with (self.out/"observations.jsonl").open("a") as log:
                log.write(json.dumps(record)+"\n")

    def stale_inputs(self):
        now = time.monotonic()
        stale = []
        for name, received, limit in (("camera observations", self.last_camera, 4),
                                      ("odometry", self.last_odom, 3),
                                      ("laser scan", self.last_scan, 2),
                                      ("SLAM map", self.last_map, 15)):
            if not received or now-received > limit:
                age = f"{now-received:.1f}s old" if received else "never received"
                stale.append(f"{name} {age} (limit {limit}s)")
        if self.pose() is None:
            stale.append("map-to-base TF missing or stale")
        return stale

    def step(self, running=True):
        rclpy.spin_once(self, timeout_sec=0.04)
        if self.track:
            self.track.sample()
        if running:
            if time.monotonic() >= self.deadline:
                raise TimeoutError("Configured active survey time limit exceeded")
            stale = self.stale_inputs()
            if stale:
                raise SurveyPaused(", ".join(stale))
            self.read_camera()

    def pending_rooms(self):
        rooms = [name for name,r in self.rooms.items() if not r["scanned"]]
        if len(self.fruit)>=3:
            return rooms
        revisits = [name for name,r in self.rooms.items()
                    if r["scanned"] and "fruit" not in r and (not rooms or self.has_missing_hint(r))]
        return revisits + rooms

    def has_missing_hint(self, room):
        return bool((set(room.get("edge_ids",())) | set(room.get("sighting_ids",()))
                     | set(room.get("door_ids",())))-self.fruit.keys())

    def wait_for_recovery(self, reason, phase=None, changed=None):
        started = time.monotonic()
        self.paused = True
        self.pending.clear()
        self.phase = None
        self.approach_pub.publish(Twist())
        state = "waiting_for_path" if changed else "waiting_for_data"
        self.get_logger().warn(f"{state}: {reason}")
        self.save(state, reason=reason, room=self.room_in_progress, phase=phase,
                  pending_rooms=self.pending_rooms())
        next_log = started+10
        stable = None
        try:
            while rclpy.ok():
                stopped = self.cancel(confirmed=False)
                self.step(False)
                stale = self.stale_inputs()
                if not stopped:
                    stale.append("awaiting Nav2 stop confirmation")
                if not self.nav.server_is_ready() or not self.spin.server_is_ready():
                    stale.append("Nav2 unavailable")
                now = time.monotonic()
                if stale or self.still is None or now-self.last_odom > .5:
                    stable = None
                elif stable is None:
                    stable = (now,self.stamp,self.odom_stamp,self.scan_stamp)
                elif (now-stable[0]>=.65 and self.last_odom-self.still>=.5
                      and min(self.stamp-stable[1],self.odom_stamp-stable[2],
                              self.scan_stamp-stable[3])>=.4e9
                      and (changed is None or changed())):
                    self.get_logger().info(f"Survey resumed after {now-started:.1f}s: {reason}")
                    self.save("surveying", resumed_from=state, room=self.room_in_progress, phase=phase)
                    return
                if now>=next_log:
                    detail = ", ".join(stale) or ("waiting for a map or pose change" if changed
                                                 else "waiting for stable frames and stationary odometry")
                    self.get_logger().warn(f"{state} ({now-started:.0f}s): {detail}")
                    next_log = now+10
            raise KeyboardInterrupt()
        finally:
            self.deadline += time.monotonic()-started
            self.pending.clear()
            self.observe_since = self.get_clock().now().nanoseconds
            self.paused = False

    def action(self, client, goal, timeout):
        end = time.monotonic()+timeout
        self.sending = accepted = client.send_goal_async(goal)
        while not accepted.done():
            self.step()
            if time.monotonic() >= end:
                raise SurveyPaused("Nav2 goal acceptance timed out")
        handle = accepted.result()
        self.sending = None
        if not handle.accepted:
            return False
        self.active = handle
        self.goal_result = result = handle.get_result_async()
        self.cancel_request = None
        self.next_cancel = 0.
        while not result.done():
            self.step()
            if time.monotonic() >= end:
                if not self.cancel(confirmed=False):
                    raise SurveyPaused("Nav2 stop confirmation pending")
                return False
        status = result.result().status
        if status not in (GoalStatus.STATUS_SUCCEEDED,GoalStatus.STATUS_ABORTED,GoalStatus.STATUS_CANCELED):
            raise SurveyPaused("Nav2 has not confirmed a terminal goal state")
        self.active = None
        self.goal_result = None
        return status == GoalStatus.STATUS_SUCCEEDED

    def cancel(self, confirmed=True):
        end = time.monotonic()+3
        terminal = (GoalStatus.STATUS_SUCCEEDED,GoalStatus.STATUS_ABORTED,GoalStatus.STATUS_CANCELED)
        while rclpy.ok():
            if self.sending is not None and self.sending.done():
                handle = self.sending.result()
                self.active = handle if handle.accepted else None
                self.sending = None
                self.next_cancel = 0.
            if self.active:
                now = time.monotonic()
                if (self.goal_result is not None and self.goal_result.done()
                        and self.goal_result.result().status in terminal):
                    self.active = self.goal_result = self.cancel_request = None
                elif now>=self.next_cancel:
                    if self.goal_result is None or self.goal_result.done():
                        self.goal_result = self.active.get_result_async()
                    if self.cancel_request is None or self.cancel_request.done():
                        self.cancel_request = self.active.cancel_goal_async()
                    self.next_cancel = now+2
            if self.sending is None and self.active is None:
                return True
            if not confirmed:
                return False
            if time.monotonic()>=end:
                raise RuntimeError("Nav2 did not confirm that the outstanding goal stopped")
            rclpy.spin_once(self,timeout_sec=.05)
        return False

    def move(self, dest, yaw=None):
        p, heading = self.robot()
        delta = dest-p
        if yaw is None:
            yaw = math.atan2(delta[1],delta[0]) if np.linalg.norm(delta)>.15 else heading
        g = NavigateToPose.Goal()
        g.pose.header.frame_id = "map"
        g.pose.header.stamp = self.get_clock().now().to_msg()
        g.pose.pose.position.x, g.pose.pose.position.y = map(float,dest)
        g.pose.pose.orientation.z,g.pose.pose.orientation.w = math.sin(yaw/2),math.cos(yaw/2)
        self.get_logger().info(f"Nav2 goal ({dest[0]:.2f}, {dest[1]:.2f})")
        if not self.action(self.nav,g,140):
            self.get_logger().warn("Navigation goal did not succeed")
            # A nearby bend can stop pure pursuit while a slower, checked
            # forward turn is still possible on the rolling costmap.
            if np.linalg.norm(self.robot()[0]-dest) < 1.25 and self.guarded_drive(dest,"local replan"):
                self.nav_failures = 0
                return True
            if self.allow_reverse and not self.nav_failures and self.retreat():
                self.get_logger().info("Short retreat completed; replanning from new odometry")
            self.nav_failures += 1
            # Replan from fresh observations while stationary. The caller
            # selects a new viewpoint or retries the measured doorway.
            stamp = self.grid_stamp
            end = time.monotonic()+2
            while self.grid_stamp == stamp and time.monotonic() < end:
                self.step()
            return False
        self.nav_failures = 0
        return np.linalg.norm(self.robot()[0]-dest) < .23

    def robot(self):
        end = time.monotonic()+3
        while (pose := self.pose()) is None:
            self.step()
            if time.monotonic()>end:
                raise SurveyPaused("Missing fresh map-to-base transform")
        return pose

    def retreat(self):
        """One straight odometry-limited recovery through the normal collision monitor."""
        def blocked(reason):
            self.get_logger().info(f"Retreat stopped: {reason}")
            return False
        if not self.allow_reverse or self.active or self.sending:
            return False
        stop_by = time.monotonic()+2
        while not (self.still and self.last_odom-self.still>.35 and time.monotonic()-self.last_odom<.2):
            self.step()
            if time.monotonic()>=stop_by:
                return blocked("no fresh stationary odometry")
        end = time.monotonic()+8
        start = None
        last_progress = time.monotonic()
        best_dx = 0.
        stale_since = None
        try:
            while time.monotonic()<end:
                scan = self.rear_scan
                now = self.get_clock().now().nanoseconds
                scan_age = (now-Time.from_msg(scan.header.stamp).nanoseconds)*1e-9 if scan else math.inf
                map_age = (now-self.turn_stamp)*1e-9
                odom_age = (now-self.rear_odom[0])*1e-9 if self.rear_odom else math.inf
                if not (0<=scan_age<=.4 and self.turn_grid is not None and 0<=map_age<=1.25
                        and 0<=odom_age<=.4 and time.monotonic()-self.last_odom<=.4):
                    self.approach_pub.publish(Twist())
                    stale_since = stale_since or time.monotonic()
                    if time.monotonic()-stale_since>.55:
                        return blocked(f"input ages scan={scan_age:.2f}, costmap={map_age:.2f}, odom={odom_age:.2f} s")
                    self.step()
                    continue
                stale_since = None
                try:
                    laser = self.tf.lookup_transform(self.base,scan.header.frame_id,Time.from_msg(scan.header.stamp)).transform
                except TransformException:
                    return blocked("missing laser transform")
                pose = self.rear_odom[1]
                q = pose.orientation
                yaw = math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
                xy = np.array([pose.position.x,pose.position.y])
                if start is None:
                    start = xy.copy()
                    initial_yaw = yaw
                dx,dy = rotation(-initial_yaw) @ (xy-start)
                if abs(dy)>.025 or abs(math.remainder(yaw-initial_yaw,math.tau))>.10 or dx>.015:
                    return blocked("odometry left straight retreat corridor")
                if dx < best_dx-.003:
                    best_dx,last_progress = dx,time.monotonic()
                elif time.monotonic()-last_progress>1.8:
                    return blocked("no measured backward progress")
                remaining = .08+dx
                if remaining<=.004:
                    return True
                q = laser.rotation
                if abs(q.x)>.04 or abs(q.y)>.04:
                    return blocked("tilted laser")
                offset = np.array([laser.translation.x,laser.translation.y])
                laser_yaw = math.atan2(2*q.z*q.w,1-2*q.z*q.z)
                if np.any(abs(offset)>self.half_extents):
                    return blocked("laser outside configured body")
                if not rear_scan_clear(scan.ranges,scan.angle_min,scan.angle_increment,
                                      scan.range_min,scan.range_max,offset,laser_yaw,self.half_extents,remaining):
                    return blocked("rear scan incomplete or occupied")
                if not forward_arc_clear(xy,yaw+math.pi,(remaining+.025)/.7,0,self.half_extents,*self.turn_grid):
                    return blocked("rear footprint path occupied or unknown")
                cmd = Twist()
                cmd.linear.x = -min(.04,max(.012,remaining*.9))
                self.approach_pub.publish(cmd)
                tick = time.monotonic()+.06
                while time.monotonic()<tick:
                    self.step()
        finally:
            self.approach_pub.publish(Twist())
        return blocked("odometry progress timed out")

    def guarded_drive(self, dest, name, margin=None):
        """Follow short checked forward segments through a measured room entrance."""
        end = time.monotonic()+25+2.5*np.linalg.norm(dest-self.robot()[0])/self.centre_speed
        waypoint = None
        next_plan = 0.
        blocked_since = None
        turn_started = None
        advance_left,advance_from = .07,None
        try:
            while time.monotonic()<end:
                p, heading = self.robot()
                error = dest-p
                remaining = np.linalg.norm(error)
                if remaining < .032:
                    if margin is None:
                        return True
                    clearance = self.turning_clearance(p[None,:])[0]
                    if self.floor.interior(name,self.fit.to_floor(p),margin) and clearance>=self.turn_radius+.008:
                        return True
                    # SLAM and the rolling map can shift during the approach.
                    # Choose a better observed turning centre before starting a sweep.
                    offsets = np.linspace(-.10,.10,11)
                    points = p+np.stack(np.meshgrid(offsets,offsets),axis=-1).reshape(-1,2)
                    points = points[self.floor.interior(name,self.fit.to_floor(points),margin)]
                    distances = self.turning_clearance(points)
                    valid = distances >= max(self.turn_radius+.015,clearance+.005)
                    if not valid.any():
                        return False
                    points = points[valid]
                    dest = points[np.argmax(distances[valid]-.12*np.linalg.norm(points-p,axis=1))]
                    error = dest-p
                    remaining = np.linalg.norm(error)
                    waypoint = None
                if remaining<.009 or self.turn_grid is None:
                    return False
                if abs(self.get_clock().now().nanoseconds-self.turn_stamp)>1.5e9:
                    return False
                try:
                    pose = self.tf.lookup_transform(self.odom_frame,self.base,Time())
                except TransformException:
                    return False
                if abs(self.get_clock().now().nanoseconds-Time.from_msg(pose.header.stamp).nanoseconds)>1e9:
                    return False
                tr = pose.transform
                xy = np.array([tr.translation.x,tr.translation.y])
                if advance_from is not None:
                    advance_left -= np.linalg.norm(xy-advance_from)
                    advance_from = None
                q = tr.rotation
                yaw = math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
                if waypoint is None or time.monotonic()>=next_plan or np.linalg.norm(waypoint-xy)<.035:
                    odom_dest = xy+rotation(yaw-heading)@error
                    waypoint = local_waypoint(xy,odom_dest,*self.turn_grid,self.half_extents)
                    if waypoint is None:
                        self.get_logger().warn(f"{name}: no local path from {p.round(2)} to {dest.round(2)} with footprint clearance")
                        return False
                    next_plan = time.monotonic()+.5
                direction = waypoint-xy
                dyaw = math.remainder(math.atan2(direction[1],direction[0])-yaw,math.tau)
                cmd = Twist()
                turning_in_place = abs(dyaw)>=.28
                rate = min(.42,self.centre_turn_rate)
                if turning_in_place and abs(dyaw)>.50:
                    radius = self.turn_radius+.04
                    if turn_distances(xy[None,:],*self.turn_grid,radius)[0]>=radius:
                        rate = self.centre_turn_rate
                cmd.angular.z = float(np.clip(2.*dyaw,-rate,rate))
                if abs(dyaw)<.28:
                    cmd.linear.x = min(self.centre_speed,.75*remaining)*math.cos(dyaw)
                clear = forward_arc_clear(xy,yaw,cmd.linear.x,cmd.angular.z,self.half_extents,*self.turn_grid)
                if not clear and turning_in_place:
                    speed = forward_turn_space(xy,yaw,advance_left,self.centre_speed,self.half_extents,*self.turn_grid)
                    if speed>0:
                        cmd.linear.x,cmd.angular.z = speed,0.
                        advance_from = xy
                        turning_in_place = False
                        clear = True
                if not clear:
                    # Stop and allow a fresh local scan before abandoning the
                    # waypoint. Never integrate motion through a blocked cell.
                    cmd = Twist()
                    waypoint = None
                    turn_started = None
                    blocked_since = blocked_since or time.monotonic()
                    if time.monotonic()-blocked_since > 1.5:
                        self.get_logger().warn(f"{name}: local collision check stopped approach, {remaining:.3f} m to goal")
                        return False
                else:
                    blocked_since = None
                    if not turning_in_place:
                        turn_started = None
                    elif turn_started is None or abs(math.remainder(yaw-turn_yaw,math.tau))>.055:
                        turn_started,turn_yaw = time.monotonic(),yaw
                    elif time.monotonic()-turn_started>2.0:
                        self.get_logger().warn(f"{name}: turn command produced too little odometry rotation; replanning")
                        return False
                self.approach_pub.publish(cmd)
                tick = time.monotonic()+.08
                while time.monotonic()<tick:
                    self.step()
            return False
        finally:
            self.approach_pub.publish(Twist())

    def second_door_view(self, name, door, centre, normal):
        """Stop along the existing forward approach, never reverse for a second vote."""
        keys = [key for key,views in self.stable.items() if any(v[0]=="door" for v in views)]
        if len(keys)!=1:
            return
        key = keys[0]
        if self.fruit.get(key[0],name)!=name:
            return
        hints = self.rooms[name].setdefault("door_ids",[])
        if key[0] not in hints:
            hints.append(key[0])
        pos = self.robot()[0]
        # Keep the lens outside the door even with drive tolerance and a forward mount.
        stop = max(.10, np.linalg.norm(self.camera[1])+.035)
        if (centre-pos)@normal < stop+.125:
            return
        goal = measured_door_segment(self.grid,pos,centre,normal,-stop,door["width_m"],self.half_extents)
        if goal is None or self.turning_clearance(goal[None,:])[0]<self.turn_radius+.008:
            return
        if self.guarded_drive(goal,name):
            self.get_logger().info(f"{name}: checking ID {key[0]} from a second doorway position")
            self.observe(name,"door",self.look_at(self.sightings[key]))

    def cross_door(self, name, entering):
        """Approach the measured gap along its normal before turning in the aisle."""
        if self.floor.scale != "auto":
            return True
        door = self.doors.get(name) or self.rooms[name].get("entrance")
        if not door:
            return False
        centre = np.mean(door["jambs_map_xy"], axis=0)
        normal = self.fit.rot[:,door["axis"]] * door["inward"]
        position = self.robot()[0]
        if entering and self.floor.interior(name,self.fit.to_floor(position),.12/self.fit.scale):
            return True
        # Observe the room from just inside the gap before picking a sweep
        # centre. Across an L-shaped return the aisle view can be occluded.
        stage = -.30
        if entering and self.has_missing_hint(self.rooms[name]):
            stage = (-.38,-.46,-.34,-.42)[self.rechecks[name]%4]
        depths = (stage, .14) if entering else (.21, -.30)
        for depth in depths:
            position = self.robot()[0]
            signed_depth = np.dot(position-centre,normal)
            # A retry from the doorway should continue into the aisle. Going
            # back to the inner waypoint would demand a U-turn between jambs.
            if not entering and signed_depth <= depth+.032:
                continue
            available = self.grid.reachable(position)
            intended = centre + depth*normal
            distance = np.linalg.norm(available-intended,axis=1)
            nearby = available[distance<=.21]
            if not len(nearby):
                goal = measured_door_segment(self.grid,position,centre,normal,depth,door["width_m"],self.half_extents)
                if goal is None:
                    self.get_logger().warn(f"{name}: no reachable staging point at measured doorway")
                    return False
                self.get_logger().info(f"{name}: following a locally checked segment through the measured doorway")
            else:
                clearance = self.grid.clearance[tuple(self.grid.cells(nearby)[:,::-1].T)]
                score = np.linalg.norm(nearby-intended,axis=1) - .5*np.minimum(clearance,.45)
                if np.linalg.norm(intended-position)<1.15:
                    local = self.turning_clearance(nearby)
                    score += 3.*np.maximum(0.,self.turn_radius+.015-local)
                goal = nearby[np.argmin(score)]
            heading = normal if entering else -normal
            if entering and depth>0 and self.current==name and len(self.sightings)==1:
                # A 14 cm entry can already crop the sign in a shallow room.
                # Sample the straight approach before passing the useful range.
                face = next(iter(self.sightings.values()))
                if np.linalg.norm(face-goal)-np.linalg.norm(self.camera[1])<.30:
                    stops = []
                    for d in (.045,.065,.085,.105):
                        if d<=signed_depth+.032:
                            continue
                        p = measured_door_segment(self.grid,position,centre,normal,d,door["width_m"],self.half_extents)
                        if p is not None:
                            stops.append(p)
                    if stops:
                        stops = np.asarray(stops)
                        safe = stops[self.turning_clearance(stops)>=self.turn_radius+.008]
                        framed = framing_pose(safe,position,face,self.camera[1])
                        if framed is not None:
                            goal = framed
                            self.get_logger().info(f"{name}: framing sign at 30-45 cm on entry")
            distance_to_goal = np.linalg.norm(goal-position)
            if distance_to_goal >= .032:
                arrived = distance_to_goal>1.15 and self.move(goal, math.atan2(heading[1],heading[0]))
                if not arrived and not self.guarded_drive(goal,name):
                    return False
            if entering and depth<0 and self.current==name:
                self.observe(name,"door",math.atan2(normal[1],normal[0])-self.camera[2])
                self.second_door_view(name,door,centre,normal)
            if entering and depth>0 and self.current==name:
                bearings = [self.look_at(point) for point in self.sightings.values()]
                for bearing in bearings or [math.atan2(normal[1],normal[0])-self.camera[2]]:
                    self.observe(name,"inside_threshold",bearing)
        return True

    def inspect_room(self, name, dest):
        self.current = name
        self.observe_since = self.get_clock().now().nanoseconds
        self.sightings.clear()
        self.stable = defaultdict(list)
        self.weak_view = False
        self.edge_tries = Counter()
        self.tight_walls = []
        # Exclude a failed turn centre during this visit. A later visit uses new
        # scans; the same small pocket may be the only safe place after it clears.
        self.blocked_turns = []
        try:
            for attempt in range(2):
                self.current = name
                self.pending.clear()
                try:
                    return self.inspect_from_door(name,dest)
                except ReplanRoom as error:
                    position = self.robot()[0]
                    self.blocked_turns.append(position.copy())
                    self.get_logger().warn(str(error))
                    if attempt == 0:
                        self.get_logger().info(f"{name}: selecting another clear observation position")
                    # A new turn centre invalidates the interior sweep, but not
                    # settled doorway evidence from this same measured entry.
                    self.stable = defaultdict(list,{k:[v for v in vs if v[0]=="door"]
                                                    for k,vs in self.stable.items() if any(v[0]=="door" for v in vs)})
                    self.sightings.clear()
                    self.tight_walls.clear()
            return False
        finally:
            self.current = None
            self.phase = None
            self.pending.clear()

    def inspect_from_door(self, name, dest):
        if not self.cross_door(name,True):
            return False
        position = self.robot()[0]
        available = self.grid.reachable(position)
        rect = self.floor.rooms[name]
        margin = np.minimum(.14/self.fit.scale, .18*(rect[2:]-rect[:2]))
        # The SLAM grid is coarser than the rolling costmap. Sample within the
        # reachable cells to find the centre of a narrow measured gap.
        offsets = np.array([(i,j) for i in (-1,0,1) for j in (-1,0,1)])*self.grid.res/3
        if self.floor.scale == "auto":
            # The coarse global 20 cm goal filter can discard the clear
            # pocket in a small side room. Once at its entrance consider
            # observed nearby cells as well; the rolling map must certify
            # the complete turn and every segment of the approach.
            cells = np.argwhere(self.grid.free & (self.grid.clearance >= min(self.half_extents)+self.grid.res/2))
            nearby = self.grid.world(cells[:,::-1])
            nearby = nearby[np.linalg.norm(nearby-position,axis=1)<.80]
            available = np.unique(np.vstack((available,nearby)),axis=0)
        available = (available[:,None,:]+offsets).reshape(-1,2)
        candidates = available[self.floor.interior(name, self.fit.to_floor(available), margin)]
        clearance = self.turning_clearance(candidates)
        valid = clearance >= self.turn_radius+.008
        for blocked in self.blocked_turns:
            valid &= np.linalg.norm(candidates-blocked,axis=1) >= .075
        if not valid.any():
            self.get_logger().warn(f"{name}: no observed room pose fits the full turn")
            return False
        candidates = candidates[valid]
        # Prefer extra sweep clearance to compensate for Nav2 arrival tolerance.
        score = np.minimum(clearance[valid]-self.turn_radius,.09) - .06*np.linalg.norm(candidates-dest,axis=1)
        # A second visit must give the camera a different view, especially where
        # a wall filled the first image. Keep the full-turn clearance filter.
        for previous in self.rooms[name]["views"]:
            score += .55*np.minimum(np.linalg.norm(candidates-previous,axis=1),.35)
        dest = candidates[np.argmax(score)]
        # Prefer a correctly framed view before driving too deep into a shallow bay.
        if len(self.sightings)==1 and not any(v[0]!="door" for views in self.stable.values() for v in views):
            face = next(iter(self.sightings.values()))
            framed = framing_pose(candidates,position,face,self.camera[1])
            if framed is not None:
                dest = framed
                self.get_logger().info(f"{name}: selecting a 30-45 cm camera view")
        if np.linalg.norm(dest-position)>.82 and not self.move(dest):
            return False
        if not self.guarded_drive(dest,name,margin):
            self.get_logger().warn(f"{name}: forward centring could not reach a turn-safe pose")
            return False
        # The velocity smoother can still be braking. Wait for stationary
        # odometry and at least two local costmap publications before spinning.
        until = time.monotonic()+4
        start_stamp = self.turn_stamp
        self.still = None
        while not (self.still and self.last_odom-self.still>.5 and self.turn_stamp-start_stamp>=.9e9):
            self.step()
            if time.monotonic()>until:
                return False
        if not self.floor.interior(name, self.fit.to_floor(self.robot()[0]), margin):
            self.get_logger().warn(f"{name}: arrived too close to the doorway for a room scan")
            return False
        actual = self.turning_clearance(self.robot()[0][None,:])[0]
        self.get_logger().info(f"{name}: turn clearance {actual:.3f} m, required {self.turn_radius:.3f} m")
        if actual < self.turn_radius:
            return False
        self.current = name
        self.pending.clear()
        self.angles.clear()
        self.hits.clear()
        self.observe_since = self.get_clock().now().nanoseconds
        try:
            door = self.doors.get(name)
            base_yaw = self.robot()[1]
            if door:
                inward = self.fit.rot[:,door["axis"]]*door["inward"]
                base_yaw = math.atan2(inward[1],inward[0])-self.camera[2]
            missing = []
            for index in range(8):
                if not self.observe(name,f"inside_{index}",base_yaw+index*math.tau/8):
                    missing.append(index)
            for index in missing:
                if not self.observe(name,f"inside_{index}_retry",base_yaw+index*math.tau/8):
                    self.get_logger().warn(f"{name}: stationary view {index} still missing; retry room")
                    return False
            for key,point in list(self.sightings.items()):
                if not any(v[0]!="door" for v in self.stable[key]):
                    self.observe(name,"aim_at_candidate",self.look_at(point))
            if len(self.angles)<15:
                self.face(base_yaw)
            if len(self.angles)<15:
                self.get_logger().warn(f"{name}: camera sweep covered {len(self.angles)}/16 sectors")
                return False
            door_hits = [view[2] for views in self.stable.values() for view in views if view[0]=="door"]
            if (door_hits or self.tight_walls) and not any(
                    v[0]!="door" for views in self.stable.values() for v in views):
                # If the sign was visible through the measured doorway, frame its
                # observed wall again. An unrelated near wall may be behind the camera.
                if door_hits:
                    wall = door_hits[0]
                else:
                    wall = min(self.tight_walls,key=lambda item:item[0])[1]
                position = self.robot()[0]
                # wall_in_view returns a point 9 cm in front of the measured wall.
                ray = wall-position
                face = wall+.09*ray/max(np.linalg.norm(ray),1e-6)
                if len(self.sightings)==1:
                    face = next(iter(self.sightings.values()))
                distance = np.linalg.norm(candidates-wall,axis=1)
                valid_view = ((distance>np.linalg.norm(position-wall)+.10)
                              & (np.linalg.norm(candidates-position,axis=1)<.45))
                if valid_view.any():
                    points = candidates[valid_view]
                    dest = framing_pose(points,position,face,self.camera[1])
                    if dest is None:
                        dest = points[np.argmax(distance[valid_view]-.3*np.linalg.norm(points-position,axis=1))]
                    if self.guarded_drive(dest,name,margin):
                        self.observe(name,"farther_from_wall",self.look_at(face))
            seen = []
            for (mid,label), views in self.stable.items():
                indoors = [v for v in views if v[0]!="door"]
                if indoors:
                    centre = np.median([v[2] for v in indoors],axis=0)
                    method = "indoor"
                elif door:
                    centre = doorway_pair(views,door,inward)
                    if centre is None:
                        continue
                    method = "door_pair"
                else:
                    continue
                if any(np.linalg.norm(v[2]-centre)>.20 for v in views):
                    self.get_logger().warn(f"{name}: ID {mid} wall estimates disagree; revisit")
                    continue
                stamps = [stamp for v in views for stamp in v[3]]
                seen.append((mid,label,centre,stamps,method))
            if len(seen)>1:
                raise RuntimeError(f"Conflicting signs inside {name}")
            room = self.rooms[name]
            if seen:
                mid,label,wall,stamps,method = seen[0]
                if ((mid in self.fruit and self.fruit[mid] != name) or
                        ("id" in room and room["id"] != mid) or
                        (mid not in self.fruit and len(self.fruit)>=3)):
                    raise RuntimeError("Conflicting room association or more than three signed rooms")
                self.fruit[mid] = name
                room.update(id=mid,fruit=label,wall_xy=wall.tolist(),frames=len(stamps),confirmation=method)
                self.get_logger().info(f"{name}: ID {mid} confirmed by {method}")
            elif self.sightings:
                room["sighting_ids"] = sorted(set(room.get("sighting_ids",())) |
                                              {mid for mid,_ in self.sightings})
            room["views"].append(self.robot()[0].tolist())
            room["revisit_priority"] = bool(not seen and (self.weak_view or self.sightings or self.tight_walls))
            room["scanned"] = True
            room.pop("deferred",None)
            if self.floor.scale == "auto":
                room["entrance"] = self.doors[name]
            self.get_logger().info(f"{name}: sweep complete, {room.get('fruit','no sign confirmed')}")
            self.save("surveying")
            return True
        finally:
            self.current = None
            self.pending.clear()

    def save(self, state, **extra):
        if self.track:
            self.track.event(state, extra)
        grid = self.grid
        if grid is None:
            self.write_manifest(state,extra)
            return
        raster = np.where(grid.wall,0,np.where(grid.free,254,205)).astype(np.uint8)[::-1]
        cv2.imwrite(str(self.out/"map.pgm"),raster)
        meta = dict(image="map.pgm",resolution=float(grid.res),origin=[*grid.origin.tolist(),0.0],
                    negate=0,occupied_thresh=.65,free_thresh=.196,mode="trinary")
        (self.out/"map.yaml").write_text(yaml.safe_dump(meta))
        image = cv2.resize(cv2.cvtColor(raster,cv2.COLOR_GRAY2BGR),None,fx=4,fy=4,interpolation=cv2.INTER_NEAREST)
        array = MarkerArray()
        if self.fit:
            for i,(name,room) in enumerate(self.rooms.items()):
                rect = self.floor.rooms[name]
                centre = self.fit.to_map((rect[:2]+rect[2:])/2)
                p = room["views"][-1] if room["views"] else centre
                complete = state in ("survey_complete","parked")
                room["sign_status"] = ("confirmed" if "fruit" in room else
                                       "unsigned" if complete else
                                       "needs_revisit" if room.get("revisit_priority") else
                                       "not_seen" if room["scanned"] else "unchecked")
                label = name+" "+room.get("fruit","empty" if complete else "--" if room["scanned"] else "?")
                marker = Marker()
                marker.header.frame_id = "map"
                marker.ns,marker.id,marker.type = "survey",i,Marker.TEXT_VIEW_FACING
                marker.pose.position.x,marker.pose.position.y = map(float,p)
                marker.pose.position.z,marker.pose.orientation.w = .25,1.
                marker.scale.z,marker.color.a = .18,1.
                marker.color.g = .85 if room["scanned"] else .5
                marker.color.b = .9
                marker.text = label
                array.markers.append(marker)
                xy = grid.cells(p)*4
                cv2.putText(image,label,(int(xy[0])-15,len(image)-4-int(xy[1])),
                            cv2.FONT_HERSHEY_SIMPLEX,.43,(120,65,0),1,cv2.LINE_AA)
                room["centre_xy"] = centre.tolist()
        self.markers.publish(array)
        cv2.imwrite(str(self.out/"rooms.png"),image)
        self.write_manifest(state,extra)

    def write_manifest(self,state,extra):
        manifest = dict(state=state,target=self.target,rooms=self.rooms,frame="map",
                        map_stamp_ns=self.grid_stamp,**extra)
        if self.floor.scale == "auto":
            manifest["scale_mode"] = "auto"
            manifest["scale_xy"] = self.fit.scale.tolist() if self.fit else None
            manifest["scale_witnesses"] = self.scale_witnesses
            if self.fit:
                manifest["map_from_reference"] = dict(
                    rotation=self.fit.rot.tolist(), reference_offset=self.fit.offset.tolist())
        path = self.out/"survey.json"
        temp = path.with_suffix(".tmp")
        temp.write_text(json.dumps(manifest,indent=2))
        temp.replace(path)

    def wait_for_path(self, reason, towards=None, footprint_blocked=False):
        # Compare the same physical sample locations even if SLAM changes the grid origin.
        pose = self.pose()
        if pose is None:
            raise SurveyPaused("Missing map-to-base transform while checking clearance")
        origin, heading = pose
        spacing = max(.05,self.grid.res)
        offsets = np.arange(-3.,3.+spacing,spacing)
        points = origin+np.stack(np.meshgrid(offsets,offsets),axis=-1).reshape(-1,2)
        def on_route(samples,start,end):
            delta = end-start
            along = np.clip(((samples-start)@delta)/max(delta@delta,1e-9),0,1)
            return np.linalg.norm(samples-start-along[:,None]*delta,axis=1)<=.42
        if towards is not None:
            points = points[on_route(points,origin,towards)]
        def occupancy(samples, origin, resolution, free):
            x,y = np.floor((samples-origin)/resolution).astype(int).T
            h,w = free.shape
            inside = (x>=0)&(x<w)&(y>=0)&(y<h)
            values = np.full(len(x),-1,dtype=np.int8)
            values[inside] = free[y[inside],x[inside]]
            return values
        before = occupancy(points,self.grid.origin,self.grid.res,self.grid.free)
        footprint_blocked = footprint_blocked or (towards is not None and not self.parking_footprint_clear())
        clear_stamp = None
        local_samples = None
        if self.turn_grid is not None:
            corner,res,blocked = self.turn_grid
            local_samples = corner+(np.argwhere(blocked)[:,::-1]+.5)*res
            if towards is not None:
                try:
                    tf = self.tf.lookup_transform(self.odom_frame,"map",Time()).transform
                    q = tf.rotation
                    rot = rotation(math.atan2(2*q.z*q.w,1-2*q.z*q.z))
                    offset = np.array([tf.translation.x,tf.translation.y])
                    local_samples = local_samples[on_route(local_samples,rot@origin+offset,rot@towards+offset)]
                except TransformException:
                    local_samples = None
        checked = time.monotonic()
        def changed():
            nonlocal checked,clear_stamp
            now = time.monotonic()
            if now-checked<2:
                return False
            checked = now
            pose = self.pose()
            if pose is None:
                return False
            if towards is not None:
                if not self.parking_footprint_clear():
                    clear_stamp = None
                    return False
                if footprint_blocked:
                    if clear_stamp is None:
                        clear_stamp = self.turn_stamp
                    return self.turn_stamp-clear_stamp>=.4e9
            xy,yaw = pose
            if np.linalg.norm(xy-origin)>.10 or abs(math.remainder(yaw-heading,math.tau))>.3:
                return True
            after = occupancy(points,self.grid.origin,self.grid.res,self.grid.free)
            if np.count_nonzero((after==1)&(before!=1))>=4:
                return True
            if local_samples is not None and self.turn_grid is not None:
                corner,res,blocked = self.turn_grid
                opened = occupancy(local_samples,corner,res,~blocked)
                required = max(4,math.ceil(.008/res**2)) if towards is not None else 4
                return np.count_nonzero(opened==1)>=required
            return False
        self.wait_for_recovery(reason,changed=changed)
        self.failed.clear()
        self.rechecks.clear()
        self.visited = [self.robot()[0]]
        self.attempts = 0

    def run(self):
        self.wait_for_recovery("Waiting for survey sensors and Nav2")
        self.start = self.robot()[0]
        self.visited = [self.start]
        self.failed = defaultdict(list)
        self.rechecks = Counter()
        self.door_probes = defaultdict(list)
        self.registration_candidate = None
        self.exit_room = None
        self.attempts = 0
        while rclpy.ok():
            try:
                self.step()
                if self.exit_room:
                    name = self.exit_room
                    self.room_in_progress = name
                    if not self.cross_door(name,False) and not self.cross_door(name,False):
                        self.wait_for_path(f"Exit through the measured doorway of {name} is blocked")
                        continue
                    self.exit_room = None
                    position = self.robot()[0]
                    dest = self.floor.aisle_goal(self.fit,self.grid,self.grid.reachable(position),position)
                    if dest is not None:
                        self.move(dest)
                self.room_in_progress = None
                if self.survey_next() and self.park():
                    return
            except SurveyPaused as error:
                self.wait_for_recovery(str(error))
        raise KeyboardInterrupt()

    def room_choices(self, fit, available, pos):
        """Prefer a credible missing ID. A view from another room never votes here."""
        unscanned = sum(not room["scanned"] for room in self.rooms.values())
        choices = []
        for name,room in self.rooms.items():
            missing_hint = self.has_missing_hint(room)
            revisit = room["scanned"]
            weak_revisit = room.get("revisit_priority") and unscanned<=2
            if revisit and ("fruit" in room or len(self.fruit)>=3
                            or self.rechecks[name]>=revisit_limit(room,self.fruit)
                            or (unscanned and not (missing_hint or weak_revisit))):
                continue
            if self.floor.scale=="auto" and name not in self.doors:
                continue
            failures = self.failed[name]
            if len(failures)>=3:
                continue
            goal = self.floor.room_goal(name,fit,self.grid,available,room["views"]+failures)
            if goal is not None:
                priority = 0 if missing_hint else 2 if revisit else 1
                # Give other unvisited rooms a chance after the first immediate
                # retry. Keep targeted visits ahead of a second lap of empty bays.
                if missing_hint and revisit and self.rechecks[name] and unscanned>2:
                    priority = 2
                choices.append((priority,len(failures)+self.rechecks[name],
                                not room.get("revisit_priority"),np.linalg.norm(goal-pos),name,goal))
        return choices

    def probe_entrance(self, name, available, pos):
        """Reobserve the expected doorway from the aisle; entry still needs measured jambs."""
        direction,face,lo,hi = self.floor.entrances[name]
        axis = int(direction in ("north","south"))
        normal = self.fit.rot[:,axis]*(1 if direction in ("east","north") else -1)
        tangent = self.fit.rot[:,1-axis]
        centre = np.array([face,(lo+hi)/2])
        mouth = self.fit.to_map(centre[::-1] if axis else centre)
        tried = self.door_probes[name]
        depth,side = (mouth-available)@normal, (available-mouth)@tangent
        aisle = (depth>=.18)&(depth<=.85)&(abs(side)<=.52)
        ref = self.fit.to_floor(available)
        for other in self.rooms:
            aisle &= ~self.floor.interior(other,ref)
        for old in tried:
            aisle &= np.linalg.norm(available-self.fit.to_map(old),axis=1)>=.16
        options = available[aisle]
        if len(tried)<4 and len(options):
            depth,side = ((.32,0.),(.44,-.23),(.44,.23),(.65,0.))[len(tried)]
            aim = mouth-depth*normal+side*tangent
            goal = options[np.argmin(np.linalg.norm(options-aim,axis=1)+.08*np.linalg.norm(options-pos,axis=1))]
            tried.append(self.fit.to_floor(goal))
            self.get_logger().info(f"{name}: observing doorway from aisle {len(tried)}/4 at {goal.round(2)}")
            delta = mouth-goal
            if self.move(goal, math.atan2(delta[1],delta[0])):
                self.failed[name].clear()
                # Wait for new map evidence after arriving at the observation point.
                stamp = self.grid_stamp
                end = time.monotonic()+2.
                while self.grid_stamp==stamp and time.monotonic()<end:
                    self.step()
            return
        offsets = np.arange(-.65,.66,max(.05,self.grid.res))
        xy = mouth+np.stack(np.meshgrid(offsets,offsets),axis=-1).reshape(-1,2)
        def doorway_cells():
            grid = self.grid
            x,y = grid.cells(xy).T
            ok = (x>=0)&(y>=0)&(x<grid.free.shape[1])&(y<grid.free.shape[0])
            cells = np.full(len(x),-1,np.int8)
            cells[ok] = np.where(grid.wall[y[ok],x[ok]],1,np.where(grid.free[y[ok],x[ok]],0,-1))
            return cells
        before = doorway_cells()
        def changed():
            pose = self.pose()
            return ((pose is not None and np.linalg.norm(pose[0]-pos)>.15)
                    or np.count_nonzero(doorway_cells()!=before)>=6)
        self.wait_for_recovery(f"{name}: waiting for a changed doorway map or pose",changed=changed)
        tried.clear()
        self.failed[name].clear()

    def survey_next(self):
        pos = self.robot()[0]
        available = self.grid.reachable(pos)
        fit,note = self.floor.register(self.grid,self.fit)
        self.get_logger().info(note)
        if fit is None and self.fit and len(self.fruit)==3 and all(r["scanned"] for r in self.rooms.values()):
            # Exploration has finished. Recheck two separated measured doorways
            # before using the previous room frame on a cluttered SLAM update.
            target_room = next((n for n,r in self.rooms.items() if r.get("fruit")==self.target),None)
            confirmed = {}
            if self.floor.scale=="auto":
                for name,previous in self.doors.items():
                    fresh = measure_entrance(self.grid,self.fit,self.floor.entrances[name],
                                             self.footprint_width+2*self.grid.res)
                    if fresh is not None:
                        jambs = np.array(fresh["jambs_map_xy"])
                        if np.max(np.linalg.norm(jambs-previous["jambs_map_xy"],axis=1))<=.12:
                            confirmed[name] = jambs.mean(axis=0)
            if target_room in confirmed and any(
                    np.linalg.norm(c-confirmed[target_room])>.65 for c in confirmed.values()):
                fit = self.fit
            else:
                stamp = self.grid_stamp
                self.wait_for_recovery("Parking: waiting for wall or doorway registration",
                                       changed=lambda: self.grid_stamp!=stamp)
                return False
        if fit and self.floor.scale == "auto" and self.fit is None:
            witness = dict(position_xy=pos.tolist(),scale_xy=fit.scale.tolist(),
                           stamp_ns=self.grid_stamp,registration=note)
            corners = np.array([self.floor.inner_lo,self.floor.inner_hi])
            if self.registration_candidate is None or max(np.linalg.norm(
                    self.registration_candidate.to_map(corners)-fit.to_map(corners),axis=1)) > .24:
                self.registration_candidate = fit
                self.scale_witnesses = [witness]
                fit = None
            elif np.linalg.norm(pos-self.scale_witnesses[0]["position_xy"]) >= .40:
                self.scale_witnesses.append(witness)
            else:
                fit = None
        if fit and self.fit:
            check = np.array([r[:2] for r in self.floor.rooms.values()])
            if np.max(np.linalg.norm(fit.to_map(check)-self.fit.to_map(check),axis=1))>.32:
                self.wait_for_path("Wall registration disagrees with confirmed rooms; waiting for relocalisation")
                return False
        if fit:
            self.fit = fit
            if self.floor.scale == "auto":
                self.doors = {}
                for name, entrance in self.floor.entrances.items():
                    # Reserve one full SLAM cell on each side of the padded
                    # footprint. The two observed jambs still determine the gap.
                    door = measure_entrance(self.grid,fit,entrance,self.footprint_width+2*self.grid.res)
                    if door is not None:
                        self.jambs_reference[name] = (door,fit.to_floor(door["jambs_map_xy"]))
                    elif name in self.jambs_reference:
                        # Keep an observed entrance when a near-field scan
                        # temporarily occludes a jamb. Reproject after SLAM adjusts.
                        previous,points = self.jambs_reference[name]
                        jambs = fit.to_map(points)
                        door = dict(previous,jambs_map_xy=jambs.tolist(),
                                    width_m=float(np.linalg.norm(jambs[0]-jambs[1])))
                    if door is not None:
                        self.doors[name] = door
                        rect = self.floor.rooms[name].copy()
                        index = door["axis"] + (2 if door["inward"] < 0 else 0)
                        rect[index] = door["face"]
                        self.floor.measured_rooms[name] = rect
            self.save("surveying")
            pending = [n for n,r in self.rooms.items() if not r["scanned"]]
            if not pending and len(self.fruit)==3:
                return True
            choices = self.room_choices(fit,available,pos)
            if not pending and self.floor.scale=="auto" and len(self.fruit)<3:
                # When every missing ID already has a stable doorway sighting,
                # refresh its entrance rather than touring unrelated empty rooms.
                strong = {n:set(r.get("door_ids",()))-self.fruit.keys()
                          for n,r in self.rooms.items() if "fruit" not in r}
                strong = {n:ids for n,ids in strong.items() if ids}
                if strong and len(set.union(*strong.values()))>=3-len(self.fruit):
                    choices = [c for c in choices if c[-2] in strong or c[0]==0]
                    if not choices:
                        name = min(strong,key=lambda n:len(self.door_probes[n]))
                        self.room_in_progress = name
                        self.probe_entrance(name,available,pos)
                        if not self.failed[name]:
                            self.rechecks[name] = 0
                        return False
            if choices:
                *_,name,goal = min(choices,key=lambda e:e[:-1])
                rechecking = self.rooms[name]["scanned"]
                self.room_in_progress = name
                self.get_logger().info(f"Scanning {name}")
                complete = self.inspect_room(name,goal)
                if rechecking:
                    self.rechecks[name] += 1
                if complete:
                    self.failed.pop(name,None)
                    self.exit_room = name
                    self.attempts = 0
                else:
                    self.failed[name].append(goal.tolist())
                    room = self.rooms[name]
                    room["deferred"] = "Could not complete a safe room sweep"
                    self.get_logger().warn(f"Deferring {name}; remaining safe rooms will be tried first")
                    self.save("room_deferred",room=name,reason=room["deferred"])
                    if self.floor.interior(name,fit.to_floor(self.robot()[0])):
                        self.exit_room = name
                self.visited.append(goal)
                return False
            if not pending and all(self.rechecks[n]>=revisit_limit(r,self.fruit) or len(self.failed[n])>=3
                                   for n,r in self.rooms.items() if "fruit" not in r):
                pending = self.pending_rooms()
                self.wait_for_path(f"No safe untried views in {', '.join(pending)}; {len(self.fruit)}/3 labels")
                return False
        remaining = [n for n,r in self.rooms.items() if not r["scanned"]]
        if self.fit and self.floor.scale=="auto" and 0<len(remaining)<=2:
            missed = [n for n,r in self.rooms.items() if r["scanned"] and "fruit" not in r
                      and len(self.fruit)<3 and self.has_missing_hint(r)
                      and self.rechecks[n]<revisit_limit(r,self.fruit) and len(self.door_probes[n])<4]
            name = min(missed or remaining,key=lambda n:(len(self.door_probes[n]),n))
            self.room_in_progress = name
            self.probe_entrance(name,available,pos)
            return False
        goal = coverage_goal(self.grid,available,self.visited,pos)
        if goal is None or self.attempts>=65:
            pending = self.pending_rooms()
            self.wait_for_path("No reachable untried viewpoint; pending "+", ".join(pending))
            return False
        self.get_logger().info("Exploring to extend or disambiguate the measured map")
        self.move(goal)
        self.visited.append(goal)
        self.attempts += 1
        return False

    def parking_footprint_clear(self):
        if self.turn_grid is None:
            return False
        now = self.get_clock().now().nanoseconds
        if abs(now-self.turn_stamp)>1.5e9:
            return False
        try:
            pose = self.tf.lookup_transform(self.odom_frame,self.base,Time())
        except TransformException:
            return False
        if abs(now-Time.from_msg(pose.header.stamp).nanoseconds)>1e9:
            return False
        p,q = pose.transform.translation,pose.transform.rotation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        return forward_arc_clear(np.array([p.x,p.y]),yaw,0.,0.,self.half_extents,*self.turn_grid)

    def enter_for_parking(self, name):
        door = self.doors.get(name)
        if door is None:
            return False
        normal = self.fit.rot[:,door["axis"]]*door["inward"]
        heading = math.atan2(normal[1],normal[0])
        reference = self.fit.to_floor(self.robot()[0])
        for other in self.floor.rooms:
            if other!=name and self.floor.interior(other,reference,.10/self.fit.scale):
                self.get_logger().info(f"Parking: leaving {other} through its measured doorway before approaching {name}")
                if not self.cross_door(other,False):
                    return False
                break
        tried = []
        for _ in range(3):
            pos,yaw = self.robot()
            if self.floor.interior(name,self.fit.to_floor(pos),.12/self.fit.scale):
                return True
            lanes = parking_lanes(self.grid,self.grid.reachable(pos),door,normal,self.half_extents)
            lanes = [(a,b) for a,b in lanes if all(np.linalg.norm(a-old)>=.14 for old in tried)]
            if not lanes:
                break
            stage,inner = lanes[0]
            tried.append(stage)
            along = (pos-stage)@normal
            aligned = (0<=along<np.linalg.norm(inner-stage)
                       and np.linalg.norm(pos-stage-along*normal)<.055
                       and abs(math.remainder(yaw-heading,math.tau))<.18)
            if not aligned:
                self.get_logger().info(f"{name}: parking via aisle pose {stage.round(2)}, heading {heading:.2f}")
                if np.linalg.norm(stage-pos)>.45 and not self.move(stage,heading):
                    continue
                if np.linalg.norm(stage-self.robot()[0])>.05 and not self.guarded_drive(stage,name):
                    continue
                if abs(math.remainder(heading-self.robot()[1],math.tau))>.12:
                    if self.turning_clearance(self.robot()[0][None,:])[0]<self.turn_radius+.015:
                        continue
                    if not self.face(heading):
                        continue
            if self.guarded_drive(inner,name):
                return True
        return False

    def park(self):
        matching = [n for n,r in self.rooms.items() if r.get("fruit")==self.target]
        if len(matching)!=1:
            raise RuntimeError(f"Expected one room for {self.target}; found {matching}")
        name = matching[0]
        self.save("survey_complete",target_room=name)
        self.get_logger().info(f"All {len(self.rooms)} physical rooms scanned; parking in {name} ({self.target})")
        centre = self.fit.to_map((self.floor.rooms[name][:2]+self.floor.rooms[name][2:])/2)
        if self.floor.scale == "auto":
            if not self.parking_footprint_clear():
                self.wait_for_path(f"Parking footprint for {name} lacks fresh confirmed clearance",
                                   towards=centre,footprint_blocked=True)
                return False
            if not self.enter_for_parking(name):
                self.wait_for_path(f"Parking approach blocked for {name}",towards=centre)
                return False
        available = self.grid.reachable(self.robot()[0])
        if self.floor.scale=="auto":
            dest = self.floor.parking_goal(name,self.fit,self.grid,available,self.doors[name],
                                           self.robot()[0],self.half_extents)
            if dest is not None:
                self.get_logger().info(f"{name}: stopping on the measured entry line at {dest.round(2)}")
            arrived = dest is not None and self.guarded_drive(dest,name)
        else:
            dest = self.floor.room_goal(name,self.fit,self.grid,available)
            arrived = dest is not None and self.move(dest)
        if not arrived:
            self.wait_for_path(f"Parking position blocked inside {name}",towards=centre)
            return False
        end = time.monotonic()+5
        self.still = None
        while self.still is None or self.last_odom-self.still<.5:
            self.step()
            if time.monotonic()>end:
                raise SurveyPaused("Waiting for stationary odometry at parking goal")
        final = self.robot()[0]
        if not self.floor.interior(name,self.fit.to_floor(final),.08/self.fit.scale):
            self.wait_for_path(f"Parking pose outside {name}")
            return False
        self.save("parked",target_room=name,start_xy=self.start.tolist(),final_xy=final.tolist())
        self.get_logger().info(f"PARKED {self.target} in {name}; results {self.out}")
        return True


def main():
    robot = os.environ["ROBOT_NAME"]
    mode = os.environ["USE_SIM_TIME"]
    if mode not in ("true","false"):
        raise ValueError("USE_SIM_TIME must be true or false")
    sim = mode=="true"
    key = Path("config/static/sim_task.yaml" if sim else "config/real_mission.yaml")
    labels = yaml.safe_load(key.read_text())["marker_id_to_fruit"]
    target = os.environ.get("TARGET_FRUIT","").strip()
    if not target or target not in labels.values():
        raise ValueError(f"Set TARGET_FRUIT to a configured fruit: {list(labels.values())}")
    scale = os.getenv("SURVEY_SCALE","auto").strip().lower() or "auto"
    if scale != "auto":
        scale = setting("SURVEY_SCALE")
    fov = math.radians(setting("CAMERA_HFOV_DEG", 60))
    offset = np.array([setting("CAMERA_X_M", .075), setting("CAMERA_Y_M", 0)])
    mount = math.radians(setting("CAMERA_YAW_DEG", 0))
    side = setting("MARKER_BLACK_M", .18)
    if (scale!="auto" and scale<=0) or side<=0 or not 0<fov<math.pi:
        raise ValueError("Invalid floor scale or camera horizontal field of view")
    floor = Floor(os.getenv("SURVEY_LAYOUT","config/survey.yaml"),scale)
    if sys.argv[1:] == ["--check-config"]:
        print(f"Survey settings OK: robot={robot}, target={target}, scale={scale}, "
              f"rooms={len(floor.rooms)}, marker_key={key}, black_square={side:g} m")
        return
    out = Path(os.getenv("SURVEY_DIR","survey-results"))/datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    out.mkdir(parents=True)
    # Let KeyboardInterrupt reach the cancellation path while DDS is still alive.
    rclpy.init(args=[],signal_handler_options=SignalHandlerOptions.NO)
    node = Survey(robot,sim,target,floor,out,(fov,offset,mount,side))
    try:
        node.run()
    except (Exception,KeyboardInterrupt) as err:
        if isinstance(err, Exception):
            node.get_logger().error(str(err))
        try:
            node.cancel()
        finally:
            node.save("incomplete",error=str(err) or type(err).__name__)
        raise
    finally:
        if node.track:
            node.track.close()
        node.destroy_node()
        rclpy.try_shutdown()
        if node.track and (out/"map.yaml").is_file():
            survey_failed = sys.exc_info()[0] is not None
            try:
                from render_survey_track import render_videos
                for video in render_videos(out):
                    print(f"Saved path video: {video}", flush=True)
            except Exception as error:
                print(f"Video export failed: {error}. Retry: make path-video RUN_DIR='{out}'", file=sys.stderr)
                if not survey_failed:
                    raise


if __name__ == "__main__":
    main()
