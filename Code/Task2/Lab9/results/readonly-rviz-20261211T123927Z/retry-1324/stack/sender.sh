#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")"
export ROS_DISTRO=humble ROS_DOMAIN_ID=184
export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface address="172.21.253.9"/></Interfaces></General></Domain></CycloneDDS>'
b=/mnt/c/Users/Micro-Star/AppData/Local/Temp/comp0182-tb111-zenoh-1.10.2/x86_64-unknown-linux-gnu/zenoh-bridge-ros2dds
exec "$b" -c sender.json
