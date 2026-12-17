"""
M8.2.2a-R2.2
ROS Feedback Interface Upgrade
V1.0.0 -> V1.1.0

Only modifies execution/ros_interface.py.
No ROS dependencies.
No robot movement commands.
"""

from pathlib import Path
import ast
import hashlib


SOURCE = Path("execution/ros_interface.py")

original = SOURCE.read_text()
source = original

changes = []


def replace_once(old, new, description):

    global source

    count = source.count(old)

    if count != 1:
        raise RuntimeError(
            f"DIL1: expected 1 match, found DIL2"
        )
