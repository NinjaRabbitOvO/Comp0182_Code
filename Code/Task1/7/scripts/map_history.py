"""Store timestamped, losslessly compressed SLAM grids for a survey replay."""
import base64
import json
import math
import os
import re
import sys
from pathlib import Path

import cv2
import numpy as np


def journal_path(robot, session):
    directory = Path(os.environ.get("LAB7_MAP_DB_DIR") or Path.home()/"lab7_maps")
    return directory.expanduser().resolve()/f"{robot}_{session}.maps.jsonl"


class MapJournal:
    def __init__(self, path):
        self.stream = path.open("x", buffering=1)
        self.start_ns = self.first_grid_ns = None
        self.previous_geometry = self.previous_grid = None

    def begin(self, now):
        if now > 0 and self.start_ns is None:
            self.stream.write(json.dumps({"stamp_ns":now,"kind":"start"})+"\n")
            self.start_ns = now

    def record(self, msg, now):
        if now <= 0 or msg.header.frame_id != "map":
            return
        self.begin(now)
        info = msg.info
        p,q = info.origin.position,info.origin.orientation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        geometry = (info.width,info.height,info.resolution,p.x,p.y,yaw)
        if not info.width or not info.height or info.resolution<=0:
            return
        values = np.asarray(msg.data,dtype=np.int8).reshape(info.height,info.width)
        grid = np.full(values.shape,205,np.uint8)
        grid[(values>=0)&(values<35)] = 254
        grid[values>=65] = 0
        if geometry==self.previous_geometry and np.array_equal(grid,self.previous_grid):
            return
        ok,image = cv2.imencode(".png",grid[::-1])
        if not ok:
            raise OSError("Could not encode the SLAM grid")
        stamp = msg.header.stamp
        item = dict(kind="grid",stamp_ns=now,source_ns=stamp.sec*10**9+stamp.nanosec,
                    width=info.width,height=info.height,resolution=info.resolution,
                    origin=[p.x,p.y,yaw],png=base64.b64encode(image).decode("ascii"))
        self.stream.write(json.dumps(item,separators=(",",":"))+"\n")
        self.first_grid_ns = self.first_grid_ns or now
        self.previous_geometry,self.previous_grid = geometry,grid

    def close(self):
        self.stream.close()


def main():
    import rclpy
    from nav_msgs.msg import OccupancyGrid
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from std_msgs.msg import String

    robot,session = sys.argv[1:3]
    if not re.fullmatch(r"[a-f0-9]{32}",session):
        raise ValueError("Invalid mapping session")
    rclpy.init()
    node = Node("survey_map_history",namespace=robot)
    journal = MapJournal(journal_path(robot,session))
    now = lambda: node.get_clock().now().nanoseconds
    qos = QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    session_pub = node.create_publisher(String,"survey/map_session",qos)
    node.create_subscription(OccupancyGrid,"/map",lambda msg: journal.record(msg,now()),qos)
    def start_on_clock():
        journal.begin(now())
        if journal.start_ns is not None:
            timer.cancel()

    timer = node.create_timer(.1,start_on_clock)
    journal.begin(now())
    session_pub.publish(String(data=session))
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt,ExternalShutdownException):
        pass
    finally:
        journal.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__=="__main__":
    main()
