"""Record Gazebo Classic model centres and simulation timestamps, independent of ROS TF."""

import csv
import math
import sys

from scripts.sim_inputs import NAMES


def record(lines, output):
    writer = csv.writer(output)
    writer.writerow(("sim_ns", "robot", "x", "y", "yaw_rad"))
    names = {model: key for key, model in NAMES.items()}
    sec = stamp = key = section = None
    position, rotation = {}, {}
    for line in lines:
        if line.startswith("  sec: "):
            sec = int(line.split()[1])
        elif line.startswith("  nsec: "):
            stamp = sec * 10**9 + int(line.split()[1])
        elif line.startswith("  name: "):
            key = names.get(line.split('"')[1])
            section = None
            position, rotation = {}, {}
        elif key and line.startswith("  position {"):
            section = position
        elif key and line.startswith("  orientation {"):
            section = rotation
        elif key and section is not None and line.startswith("    "):
            axis, value = line.strip().split(": ", 1)
            section[axis] = float(value)
            if len(rotation) == 4:
                x, y, z, w = (rotation[a] for a in "xyzw")
                yaw = math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))
                writer.writerow((stamp, key, position["x"], position["y"], yaw))
                key = None


if __name__ == "__main__":
    with open(sys.argv[1], "x", newline="", buffering=1) as output:
        record(sys.stdin, output)
