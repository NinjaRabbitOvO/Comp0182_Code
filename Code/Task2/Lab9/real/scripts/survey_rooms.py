"""Survey the fixed Lab 7 floor from an unknown start using fresh SLAM and camera data."""
import json
import math
import os
import sys
import time
from collections import defaultdict, deque
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
import rclpy
import yaml
from action_msgs.msg import GoalStatus
from nav2_msgs.action import BackUp, NavigateToPose, Spin
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from survey_geometry import Floor, Grid, coverage_goal, marker_vector, rotation
from survey_measure import measure_entrance


def setting(name, default=None):
    value = os.getenv(name)
    if not value and default is None:
        raise ValueError(f"Set {name} for the measured physical arena/camera (see SURVEY.md)")
    value = float(value or default)
    if not math.isfinite(value):
        raise ValueError(f"Invalid {name}")
    return value


class Survey(Node):
    def __init__(self, robot, sim, target, floor, output, camera):
        super().__init__("room_survey", namespace=robot, parameter_overrides=[
            Parameter("use_sim_time", Parameter.Type.BOOL, sim)])
        self.target, self.floor, self.out, self.camera = target, floor, output, camera
        self.clock_name = "ros_sim" if sim else "ros_system"
        self.base = robot + "/base_footprint"
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.nav = ActionClient(self, NavigateToPose, "/navigate_to_pose")
        self.spin = ActionClient(self, Spin, "/spin")
        self.back_up = ActionClient(self, BackUp, "/backup")
        self.nav_failures = 0
        self.active = self.grid = self.fit = self.current = None
        self.sending = None
        self.last_camera = self.last_odom = self.stamp = 0
        self.still = None
        self.last_map = 0
        self.grid_stamp = None
        self.scale_witnesses = []
        self.doors = {}
        self.observe_since = 0
        self.pending = deque(maxlen=80)
        self.rooms = {k: {"scanned": False, "views": []} for k in floor.rooms}
        self.fruit = {}
        self.angles = set()
        self.hits = defaultdict(list)
        self.camera_exec = self.camera_node = self.local = None
        self.deadline = time.monotonic() + setting("SURVEY_TIMEOUT", 1500)
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, "/map", self.on_map, map_qos)
        self.create_subscription(Odometry, "odom", self.on_odom, qos_profile_sensor_data)
        self.markers = self.create_publisher(MarkerArray, "survey/rooms", map_qos)
        self.track = None
        if os.getenv("LAB7_RECORD_PATH") == "1":
            from survey_track import SurveyTrack
            self.track = SurveyTrack(self)
        camera_node = self
        if not sim and os.environ.get("ROS_LOCALHOST_ONLY", "0") != "1":
            # The supplied decoder deliberately publishes vision on a local DDS participant.
            self.local = Context()
            old = os.environ.get("ROS_LOCALHOST_ONLY")
            os.environ["ROS_LOCALHOST_ONLY"] = "1"
            try:
                rclpy.init(args=[], context=self.local)
                self.camera_node = Node("survey_camera_input", namespace=robot, context=self.local)
            finally:
                if old is None:
                    os.environ.pop("ROS_LOCALHOST_ONLY", None)
                else:
                    os.environ["ROS_LOCALHOST_ONLY"] = old
            self.camera_exec = SingleThreadedExecutor(context=self.local)
            self.camera_exec.add_node(self.camera_node)
            camera_node = self.camera_node
        camera_node.create_subscription(String, "vision/observations", self.on_camera, 10)

    def on_map(self, msg):
        if msg.header.frame_id != "map" or abs(msg.info.origin.orientation.w) < .99999:
            raise RuntimeError("Expected an axis-aligned RTAB-Map grid in frame map")
        p = msg.info.origin.position
        self.grid = Grid(np.array(msg.data).reshape(msg.info.height, msg.info.width),
                         [p.x,p.y], msg.info.resolution)
        self.last_map = time.monotonic()
        self.grid_stamp = Time.from_msg(msg.header.stamp).nanoseconds
        if self.track:
            self.track.map_history.record(msg,self.get_clock().now().nanoseconds)

    def on_odom(self, msg):
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        if abs(self.get_clock().now().nanoseconds-stamp) > 1e9:
            return
        v = msg.twist.twist
        now = time.monotonic()
        if math.hypot(v.linear.x,v.linear.y) < .018 and abs(v.angular.z) < .035:
            self.still = self.still or now
        else:
            self.still = None
        self.last_odom = now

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
            return
        if "marker_corners" not in frame:
            raise RuntimeError("The decoder needs the survey version of scripts/aruco.py")
        self.stamp = stamp
        self.last_camera = time.monotonic()
        if self.current and stamp >= self.observe_since:
            self.pending.append(frame)

    def read_camera(self):
        while self.pending:
            f = self.pending[0]
            pose = self.pose(f["source_stamp_ns"])
            if pose is None and self.stamp-f["source_stamp_ns"] < 500000000:
                return
            self.pending.popleft()
            if pose is None:
                continue
            point, yaw = pose
            if not self.floor.interior(self.current, self.fit.to_floor(point)):
                continue
            fov, offset, mount, side = self.camera
            camera_xy = point + rotation(yaw) @ offset
            self.angles.add(int(((yaw+mount) % math.tau) / math.tau * 16))
            for mid, label, corners in zip(f["ids"],f["labels"],f["marker_corners"]):
                vec = marker_vector(corners,f["image_width"],f["image_height"],fov,side)
                if vec is None:
                    continue
                delta = rotation(yaw+mount) @ vec
                bearing = math.atan2(delta[1],delta[0])
                inside_face = camera_xy+delta-0.09*delta/np.linalg.norm(delta)
                hit = self.grid.wall_in_view(camera_xy, bearing)
                if (hit is None or np.linalg.norm(hit-inside_face) > .16+.035*np.linalg.norm(vec)
                        or not self.floor.interior(self.current,self.fit.to_floor(inside_face),-.04)
                        or not self.floor.interior(self.current,self.fit.to_floor(hit),-.035)):
                    continue
                if not label:
                    raise RuntimeError(f"Unassigned marker ID {mid} in {self.current}; update the fruit key")
                self.hits[(mid,label)].append((f["source_stamp_ns"], hit))

    def step(self, running=True):
        if self.camera_exec:
            self.camera_exec.spin_once(timeout_sec=0.)
        rclpy.spin_once(self, timeout_sec=0.04)
        if self.track:
            self.track.sample()
        self.read_camera()
        now = time.monotonic()
        if now >= self.deadline:
            raise TimeoutError("Survey deadline exceeded")
        if running and (now-self.last_camera > 4 or now-self.last_odom > 3 or now-self.last_map > 15):
            raise RuntimeError("Lost fresh camera, odometry or live SLAM map")

    def action(self, client, goal, timeout):
        end = time.monotonic()+timeout
        self.sending = accepted = client.send_goal_async(goal)
        while not accepted.done():
            self.step()
            if time.monotonic() >= end:
                raise TimeoutError("Nav2 goal acceptance timed out")
        handle = accepted.result()
        self.sending = None
        if not handle.accepted:
            return False
        self.active = handle
        result = handle.get_result_async()
        while not result.done():
            self.step()
            if time.monotonic() >= end:
                self.cancel()
                return False
        self.active = None
        return result.result().status == GoalStatus.STATUS_SUCCEEDED

    def cancel(self):
        if self.sending is not None and rclpy.ok():
            end = time.monotonic()+3
            while not self.sending.done() and time.monotonic()<end:
                rclpy.spin_once(self, timeout_sec=.05)
            if not self.sending.done():
                raise RuntimeError("Nav2 goal acceptance is unknown; check the robot stop")
            handle = self.sending.result()
            self.active = handle if handle.accepted else None
            self.sending = None
        if self.active and rclpy.ok():
            result = self.active.get_result_async()
            done = self.active.cancel_goal_async()
            end = time.monotonic()+3
            while not result.done() and time.monotonic()<end:
                rclpy.spin_once(self, timeout_sec=.05)
            if not result.done():
                raise RuntimeError("Nav2 did not confirm the survey goal stopped")
            self.active = None

    def move(self, dest):
        p, heading = self.robot()
        delta = dest-p
        yaw = math.atan2(delta[1],delta[0]) if np.linalg.norm(delta)>.15 else heading
        g = NavigateToPose.Goal()
        g.pose.header.frame_id = "map"
        g.pose.header.stamp = self.get_clock().now().to_msg()
        g.pose.pose.position.x, g.pose.pose.position.y = map(float,dest)
        g.pose.pose.orientation.z,g.pose.pose.orientation.w = math.sin(yaw/2),math.cos(yaw/2)
        self.get_logger().info(f"Nav2 goal ({dest[0]:.2f}, {dest[1]:.2f})")
        if not self.action(self.nav,g,140):
            self.get_logger().warn("Navigation goal did not succeed")
            self.nav_failures += 1
            if self.nav_failures >= 3:
                raise RuntimeError("Three navigation attempts failed; check Nav2 start cell and clearance")
            if self.back_up.server_is_ready():
                # A forward approach can stop on an inflated corner. Only ask the
                # collision-checked Nav2 behavior to retrace a short distance.
                retreat = BackUp.Goal()
                retreat.target.x, retreat.speed, retreat.time_allowance.sec = -.18, .05, 8
                self.get_logger().warn("Trying a short collision-checked Nav2 retreat")
                self.action(self.back_up,retreat,12)
            return False
        self.nav_failures = 0
        return np.linalg.norm(self.robot()[0]-dest) < .23

    def robot(self):
        end = time.monotonic()+3
        while (pose := self.pose()) is None:
            self.step()
            if time.monotonic()>end:
                raise RuntimeError("Missing fresh map-to-base transform")
        return pose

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
        depths = (-.30, .21) if entering else (.21, -.30)
        for depth in depths:
            position = self.robot()[0]
            available = self.grid.reachable(position)
            intended = centre + depth*normal
            distance = np.linalg.norm(available-intended,axis=1)
            nearby = available[distance<=.21]
            if not len(nearby):
                self.get_logger().warn(f"{name}: no reachable staging point at measured doorway")
                return False
            clearance = self.grid.clearance[tuple(self.grid.cells(nearby)[:,::-1].T)]
            score = np.linalg.norm(nearby-intended,axis=1) - .5*np.minimum(clearance,.45)
            goal = nearby[np.argmin(score)]
            if np.linalg.norm(goal-position)>.16 and not self.move(goal):
                return False
        return True

    def inspect_room(self, name, dest):
        if not self.cross_door(name,True) or not self.move(dest):
            return False
        rect = self.floor.rooms[name]
        margin = np.minimum(.17/self.fit.scale, .22*(rect[2:]-rect[:2]))
        if not self.floor.interior(name, self.fit.to_floor(self.robot()[0]), margin):
            self.get_logger().warn(f"{name}: arrived too close to the doorway for a room scan")
            return False
        self.current = name
        self.pending.clear()
        self.angles.clear()
        self.hits.clear()
        self.observe_since = self.get_clock().now().nanoseconds
        try:
            goal = Spin.Goal()
            goal.target_yaw = math.tau
            goal.time_allowance.sec = 45
            if not self.action(self.spin,goal,65) or len(self.angles)<15:
                self.get_logger().warn(f"{name}: camera sweep covered {len(self.angles)}/16 sectors")
                return False
            seen = []
            for (mid,label), hits in self.hits.items():
                points = np.array([p for _,p in hits])
                centre = np.median(points,axis=0)
                stamps = [s for (s,_),d in zip(hits,np.linalg.norm(points-centre,axis=1)) if d<.20]
                if len(stamps)>=3 and stamps[-1]-stamps[0]>=100000000:
                    seen.append((mid,label,centre,stamps))
            if len(seen)>1:
                raise RuntimeError(f"Conflicting signs inside {name}")
            room = self.rooms[name]
            if seen:
                mid,label,wall,stamps = seen[0]
                if ((mid in self.fruit and self.fruit[mid] != name) or
                        ("id" in room and room["id"] != mid) or
                        (mid not in self.fruit and len(self.fruit)>=3)):
                    raise RuntimeError("Conflicting room association or more than three signed rooms")
                self.fruit[mid] = name
                room.update(id=mid,fruit=label,wall_xy=wall.tolist(),frames=len(stamps))
            room["views"].append(self.robot()[0].tolist())
            room["scanned"] = True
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

    def run(self):
        end = time.monotonic()+60
        while not (self.grid and self.last_camera and self.last_odom and self.pose()
                   and self.nav.server_is_ready() and self.spin.server_is_ready()):
            self.step(False)
            if time.monotonic()>end:
                raise RuntimeError("Start mapping, Nav2 and the survey-compatible camera decoder")
        start = self.robot()[0]
        visited = [start]
        failed = defaultdict(list)
        candidate = None
        for _ in range(65):
            pos = self.robot()[0]
            available = self.grid.reachable(pos)
            fit,note = self.floor.register(self.grid)
            self.get_logger().info(note)
            if fit and self.floor.scale == "auto" and self.fit is None:
                witness = dict(position_xy=pos.tolist(),scale_xy=fit.scale.tolist(),
                               stamp_ns=self.grid_stamp,registration=note)
                corners = np.array([self.floor.inner_lo,self.floor.inner_hi])
                if candidate is None or max(np.linalg.norm(
                        candidate.to_map(corners)-fit.to_map(corners),axis=1)) > .24:
                    candidate = fit
                    self.scale_witnesses = [witness]
                    fit = None
                elif np.linalg.norm(pos-self.scale_witnesses[0]["position_xy"]) >= .40:
                    self.scale_witnesses.append(witness)
                else:
                    fit = None
            if fit and self.fit:
                check = np.array([r[:2] for r in self.floor.rooms.values()])
                if np.max(np.linalg.norm(fit.to_map(check)-self.fit.to_map(check),axis=1))>.32:
                    raise RuntimeError("Wall registration changed; room identities need a new survey")
            if fit:
                self.fit = fit
                if self.floor.scale == "auto":
                    self.doors = {}
                    for name, entrance in self.floor.entrances.items():
                        door = measure_entrance(self.grid,fit,entrance)
                        if door is not None:
                            self.doors[name] = door
                            rect = self.floor.rooms[name].copy()
                            index = door["axis"] + (2 if door["inward"] < 0 else 0)
                            rect[index] = door["face"]
                            self.floor.measured_rooms[name] = rect
            if fit:
                self.save("surveying")
                pending = [n for n,r in self.rooms.items() if not r["scanned"]]
                if not pending and len(self.fruit)==3:
                    break
                if not pending:
                    pending = [n for n,r in self.rooms.items() if "fruit" not in r and len(r["views"])<2]
                    if not pending:
                        raise RuntimeError(f"All rooms inspected; confirmed {len(self.fruit)}/3 signed rooms")
                if all(len(failed[name]) >= 3 for name in pending):
                    raise RuntimeError(f"No successful safe scan after three viewpoints in {pending}")
                choices = []
                for name in pending:
                    if self.floor.scale == "auto" and name not in self.doors:
                        continue
                    room = self.rooms[name]
                    if len(failed[name])>=3:
                        continue
                    goal = self.floor.room_goal(name,fit,self.grid,available,room["views"]+failed[name])
                    if goal is not None:
                        choices.append((np.linalg.norm(goal-pos)+.7*len(failed[name]),name,goal))
                if choices:
                    _,name,goal = min(choices,key=lambda e:e[0])
                    self.get_logger().info(f"Scanning {name}")
                    if not self.inspect_room(name,goal):
                        failed[name].append(goal.tolist())
                    else:
                        if not self.cross_door(name,False):
                            if not self.cross_door(name,False):
                                raise RuntimeError(f"Could not safely exit {name} through its measured doorway")
                        position = self.robot()[0]
                        exit_goal = self.floor.aisle_goal(fit,self.grid,
                                                          self.grid.reachable(position),position)
                        if exit_goal is not None:
                            self.get_logger().info(f"Leaving {name} via the common aisle")
                            self.move(exit_goal)
                    visited.append(goal)
                    continue
            goal = coverage_goal(self.grid,available,visited)
            if goal is None:
                raise RuntimeError("No further reachable viewpoint; survey incomplete")
            self.get_logger().info("Exploring to extend or disambiguate the measured map")
            self.move(goal)
            visited.append(goal)
        else:
            raise RuntimeError("Viewpoint budget exceeded")
        matching = [n for n,r in self.rooms.items() if r.get("fruit")==self.target]
        if len(matching)!=1:
            raise RuntimeError(f"Expected one room for {self.target}; found {matching}")
        name = matching[0]
        self.save("survey_complete",target_room=name)
        self.get_logger().info(f"All {len(self.rooms)} physical rooms scanned; parking in {name} ({self.target})")
        available = self.grid.reachable(self.robot()[0])
        dest = self.floor.room_goal(name,self.fit,self.grid,available)
        if dest is None or not self.cross_door(name,True) or not self.move(dest):
            raise RuntimeError("Parking navigation failed")
        end = time.monotonic()+5
        self.still = None
        while self.still is None or self.last_odom-self.still<.5:
            self.step()
            if time.monotonic()>end:
                raise RuntimeError("No stationary odometry at parking goal")
        final = self.robot()[0]
        if not self.floor.interior(name,self.fit.to_floor(final),.08/self.fit.scale):
            raise RuntimeError("Final footprint centre outside the target room")
        self.save("parked",target_room=name,start_xy=start.tolist(),final_xy=final.tolist())
        self.get_logger().info(f"PARKED {self.target} in {name}; results {self.out}")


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
        try:
            node.cancel()
        finally:
            node.save("incomplete",error=str(err))
        raise
    finally:
        if node.track:
            node.track.close()
        if node.camera_exec:
            node.camera_exec.shutdown()
            node.camera_node.destroy_node()
            node.local.try_shutdown()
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
