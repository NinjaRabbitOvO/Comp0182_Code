"""Start navigation for one simulated robot."""

import os
from pathlib import Path
from runpy import run_path
from tempfile import TemporaryDirectory

import yaml
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    OpaqueFunction,
    RegisterEventHandler,
    SetLaunchConfiguration,
)
from launch.event_handlers import OnShutdown
from launch.frontend.parse_substitution import parse_substitution
from launch.substitutions import LaunchConfiguration
from launch.utilities import perform_substitutions
from launch_ros.actions import (
    Node,
    PushRosNamespace,
    SetParameter,
    SetParametersFromFile,
    SetRemap,
)


def scope_parameters(context, name):
    """Put the Nav2 parameters under the names of this robot's nodes."""
    template = (Path(__file__).resolve().parents[1] / "config/static/nav2.yaml").read_text(encoding="utf-8")
    parameters = yaml.safe_load(perform_substitutions(context, parse_substitution(template)))
    if os.environ.get("LAB8_FIELD_SERIAL") == "1":
        field_file = Path(__file__).resolve().parents[1] / "config/field_serial.yaml"
        field = yaml.safe_load(field_file.read_text())
        local = parameters["local_costmap"]["local_costmap"]["ros__parameters"]
        local["resolution"] = 0.01
        controller = parameters["controller_server"]["ros__parameters"]
        controller["goal_checker"].update(xy_goal_tolerance=field["nav_goal_tolerance_m"],
                                          stateful=False, yaw_goal_tolerance=3.14)
        controller["goal_checker_plugins"].append("field_final_goal_checker")
        controller["field_final_goal_checker"] = dict(
            controller["goal_checker"], xy_goal_tolerance=field["final_nav_goal_tolerance_m"])
        controller["FollowPath"].update(rotate_to_heading_min_angle=0.045, desired_linear_vel=0.07)
        controller["progress_checker"]["movement_time_allowance"] = 25.0
    directory = TemporaryDirectory(prefix=f"{name}_nav_")
    path = Path(directory.name) / "nav2.yaml"
    path.write_text(yaml.safe_dump({name: parameters}), encoding="utf-8")
    return [
        RegisterEventHandler(OnShutdown(on_shutdown=lambda *_: directory.cleanup())),
        SetParametersFromFile(str(path)),
    ]


def navigate_robot(context):
    name = LaunchConfiguration("robot_name").perform(context)
    actions = run_path(str(Path(__file__).with_name("nav.launch.py")))["_nodes"](context)
    # scope the tuning variables before starting the servers and costmaps
    first_node = next(i for i, action in enumerate(actions) if isinstance(action, Node))
    actions.insert(first_node, OpaqueFunction(function=scope_parameters, args=[name]))
    return [
        PushRosNamespace(name),
        SetParameter(name="use_sim_time", value=True),
        # the planner and its client both use this absolute service name
        SetRemap(src="/student_plan", dst=f"/{name}/student_plan"),
        *actions,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("robot_name", description="Robot namespace, e.g. tb_ada"),
        SetLaunchConfiguration("use_sim_time", "true"),
        OpaqueFunction(function=navigate_robot),
    ])
