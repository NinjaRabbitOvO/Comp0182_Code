"""Control-machine-only, wall-clock Nav2 with outputs isolated for preflight."""
import json
import os
from pathlib import Path
import yaml
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    if os.environ.get("ROS_DOMAIN_ID") != "184":
        raise ValueError("Expected the isolated control domain")
    here=Path(__file__).parent
    nodes=[]
    for n in ("tb_111","tb_116"):
        text=(here/"course-nav.yaml").read_text()
        values=yaml.safe_load((here/"course-tuning.yaml").read_text())
        values.update(agent_name=n, max_speed_mps=.04, max_turn_rate_radps=.22,
                      path_lookahead_m=.12,goal_position_tolerance_m=.02,goal_heading_tolerance_rad=3.14159,
                      collision_footprint=json.dumps([[.15,.15],[.15,-.15],[-.15,-.15],[-.15,.15]]))
        for key,value in values.items():
            text=text.replace("$(var "+key+")",str(value))
        raw=yaml.safe_load(text)
        cm=raw["collision_monitor"]["ros__parameters"]
        cm["cmd_vel_out_topic"]="/"+n+"/collision_checked"
        cm["transform_tolerance"]=.25
        controller=raw["controller_server"]["ros__parameters"]
        controller["FollowPath"]["rotate_to_heading_min_angle"]=.40
        controller["progress_checker"]["movement_time_allowance"]=25.0
        params=here/(n+"-nav.yaml")
        sections=("controller_server","local_costmap","velocity_smoother","collision_monitor")
        params.write_text(yaml.safe_dump({n:{s:raw[s] for s in sections}}))
        for package,exe in [("nav2_controller","controller_server"),("nav2_velocity_smoother","velocity_smoother"),
                            ("nav2_collision_monitor","collision_monitor")]:
            nodes.append(Node(package=package,executable=exe,name=exe,namespace=n,output="screen",
                parameters=[str(params),{"use_sim_time":False}],
                remappings=[("cmd_vel","cmd_vel_nav")] if exe!="collision_monitor" else []))
        nodes.append(Node(package="nav2_lifecycle_manager",executable="lifecycle_manager",name="swap_lifecycle",
            namespace=n,output="screen",parameters=[{"autostart":True,"use_sim_time":False,
            "node_names":["controller_server","velocity_smoother","collision_monitor"]}]))
    return LaunchDescription(nodes)
