"""Collect stationary Gazebo and map-frame observations. This node only subscribes."""

import argparse
import hashlib
import json
import math
import subprocess
import time
from datetime import datetime, timezone
from pathlib import Path

import cv2
import rclpy
import yaml
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from tf2_ros import Buffer, TransformException, TransformListener

from scripts.sim_inputs import NAMES

FIELD = Path(__file__).resolve().parents[1] / "maps/field-320x300"


def stamp(t):
    return t.sec + t.nanosec * 1e-9


def gazebo_pose(model):
    result = subprocess.run(["gz", "model", "-m", model, "-p"], check=True,
                            capture_output=True, text=True, timeout=8)
    x, y, z, roll, pitch, yaw = map(float, result.stdout.split())
    return [x, y, yaw]


def check_map(msg):
    meta = yaml.safe_load((FIELD / "field.yaml").read_text())
    image = cv2.imread(str(FIELD / meta["image"]), cv2.IMREAD_GRAYSCALE)
    expected = []
    for row in image[::-1]:
        for pixel in row:
            occ = 1 - int(pixel) / 255
            expected.append(100 if occ > meta["occupied_thresh"] else
                            0 if occ < meta["free_thresh"] else -1)
    origin = msg.info.origin
    if (msg.header.frame_id != "map" or image.shape != (msg.info.height, msg.info.width)
            or not math.isclose(msg.info.resolution, meta["resolution"], rel_tol=1e-6)
            or math.dist((origin.position.x, origin.position.y), meta["origin"][:2]) > 1e-6
            or (origin.orientation.x, origin.orientation.y, origin.orientation.z,
                abs(origin.orientation.w)) != (0., 0., 0., 1.)
            or list(msg.data) != expected):
        raise ValueError("Live /map differs from field.yaml / field.pgm")
    return dict(width=msg.info.width, height=msg.info.height, resolution_m=meta["resolution"],
                origin=meta["origin"], matching_cells=len(expected),
                pgm_sha256=hashlib.sha256((FIELD / meta["image"]).read_bytes()).hexdigest(),
                world_sha256=hashlib.sha256((FIELD / "field.world").read_bytes()).hexdigest())


def collect(node, *, navigation_idle=False, amcl_only=False):
    tf = Buffer()
    listener = TransformListener(tf, node)
    maps, clock, odom = [], [], {key: [] for key in NAMES}
    node.create_subscription(OccupancyGrid, "/map", maps.append,
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_subscription(Clock, "/clock", lambda msg: clock.__setitem__(slice(None), [stamp(msg.clock)]),
                             qos_profile_sensor_data)

    def record(key, msg):
        if msg.child_frame_id != f"{NAMES[key]}/base_footprint":
            raise ValueError(f"Wrong odometry frame: {msg.child_frame_id}")
        p, v = msg.pose.pose.position, msg.twist.twist
        odom[key].append((stamp(msg.header.stamp), p.x, p.y,
                          math.hypot(v.linear.x, v.linear.y), abs(v.angular.z)))

    for key, model in NAMES.items():
        node.create_subscription(Odometry, f"/{model}/odom", lambda m, k=key: record(k, m),
                                 qos_profile_sensor_data)
    deadline = time.monotonic() + 100

    def spin():
        if time.monotonic() >= deadline:
            raise TimeoutError(f"No fresh stationary snapshot; map={len(maps)}, clock={clock}, "
                               f"odom counts={[len(s) for s in odom.values()]}")
        rclpy.spin_once(node, timeout_sec=0.1)

    while not (maps and clock and all(odom.values())):
        spin()
    metadata = check_map(maps[-1])
    while True:
        spin()
        try:
            transforms = {k: tf.lookup_transform("map", f"{n}/base_footprint", Time())
                          for k, n in NAMES.items()}
        except TransformException:
            continue
        if all(abs(clock[0] - stamp(t.header.stamp)) < 0.35 for t in transforms.values()):
            break
    first = {} if amcl_only else {k: gazebo_pose(n) for k, n in NAMES.items()}
    for samples in odom.values():
        samples.clear()
    while not all(len(s) >= 10 and s[-1][0] - s[0][0] >= 2.0 for s in odom.values()):
        spin()
    robots = {}
    for k, n in NAMES.items():
        t = tf.lookup_transform("map", f"{n}/base_footprint", Time())
        age = clock[0] - stamp(t.header.stamp)
        if abs(age) > 0.35 or abs(clock[0] - odom[k][-1][0]) > 0.35:
            raise ValueError(f"{k}: stale transform or odometry")
        p, q = t.transform.translation, t.transform.rotation
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))
        samples = odom[k]
        speed = max(s[3] for s in samples)
        turn = max(s[4] for s in samples)
        drift = max(math.dist(samples[0][1:3], s[1:3]) for s in samples)
        publishers = node.get_publishers_info_by_topic(f"/{n}/cmd_vel")
        pubs = len(publishers)
        permitted = navigation_idle and all(p.node_name == "collision_monitor"
                                             and p.node_namespace == f"/{n}" for p in publishers)
        if speed > .005 or turn > .02 or drift > .005 or (pubs and not permitted):
            raise ValueError(f"{k}: stationary check failed ({speed}, {turn}, {drift}, {pubs})")
        robots[k] = dict(model=n, map_tf=[p.x, p.y, yaw], tf_stamp_s=stamp(t.header.stamp),
                         tf_age_s=age,
                         cmd_vel_publishers=pubs, odom_samples=len(samples),
                         odom_window_s=[samples[0][0], samples[-1][0]], max_speed_mps=speed,
                         max_turn_radps=turn, max_odom_drift_m=drift)
        if not amcl_only:
            truth = gazebo_pose(n)
            if math.dist(first[k][:2], truth[:2]) > .005:
                raise ValueError(f"{k}: Gazebo model moved during snapshot")
            robots[k].update(gazebo_world=truth, gazebo_world_first=first[k],
                             tf_truth_error_m=math.dist((p.x, p.y), truth[:2]))
    listener.unregister()
    return dict(captured_utc=datetime.now(timezone.utc).isoformat(), frame="map",
                map=metadata, robots=robots)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--amcl-only", action="store_true",
                        help="sample only ROS map TF and odometry, without querying Gazebo")
    parser.add_argument("--navigation-idle", action="store_true",
                        help="allow the idle Nav2 collision monitor during the post-run stationary check")
    parser.add_argument("--rooms", nargs=2, metavar=("A_ROOM", "B_ROOM"),
                        choices=tuple(f"R{i}" for i in range(1, 9)))
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node("field_read_only_snapshot")
    try:
        snapshot = collect(node, navigation_idle=args.navigation_idle, amcl_only=args.amcl_only)
        if args.rooms:
            snapshot["start_rooms"] = dict(zip(("A", "B"), args.rooms))
        args.output.write_text(json.dumps(snapshot, indent=2) + "\n")
    finally:
        node.destroy_node()
        rclpy.shutdown()
