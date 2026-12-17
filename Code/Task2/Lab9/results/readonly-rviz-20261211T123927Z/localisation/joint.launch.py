"""One control-side map and two independent physical-clock AMCL filters."""
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    names = ["tb_111","tb_116"]
    nodes = [Node(package="nav2_map_server", executable="map_server", name="map_server",
                  parameters=[{"use_sim_time": False, "frame_id":"map",
                               "yaml_filename":"/view/localisation/field.yaml"}],output="screen")]
    for name in names:
        nodes.append(Node(package="nav2_amcl",executable="amcl",namespace=name,name="amcl",
                          parameters=[{"use_sim_time":False,"global_frame_id":"map",
                                       "base_frame_id":name+"/base_footprint","odom_frame_id":name+"/odom",
                                       "map_topic":"/map","scan_topic":"/"+name+"/scan",
                                       "tf_broadcast":True,"set_initial_pose":False,"always_reset_initial_pose":True,
                                       "min_particles":500,"max_particles":2000,"max_beams":120,
                                       "update_min_d":0.05,"update_min_a":0.05}],output="screen"))
    nodes.append(Node(package="nav2_lifecycle_manager",executable="lifecycle_manager",
                      name="joint_localisation_manager",parameters=[{"use_sim_time":False,
                      "node_names":["map_server"]+["/"+n+"/amcl" for n in names],
                      "autostart":True,"bond_timeout":0.0,"attempt_respawn_reconnection":False}],
                      output="screen"))
    return LaunchDescription(nodes)
