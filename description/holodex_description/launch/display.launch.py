"""Show the HoloDex model in RViz.

  ros2 launch holodex_description display.launch.py                 # sliders for the wheels
  ros2 launch holodex_description display.launch.py gui:=false      # wheels follow /joint_states (robot or sim)
  ros2 launch holodex_description display.launch.py use_sim_time:=true gui:=false
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory("holodex_description")
    xacro_file = os.path.join(share, "urdf", "holodex.urdf.xacro")
    gui = LaunchConfiguration("gui")
    rviz = LaunchConfiguration("rviz")
    use_sim_time = LaunchConfiguration("use_sim_time")
    robot_description = ParameterValue(Command(["xacro ", xacro_file]), value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true", description="joint_state_publisher_gui sliders"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        Node(package="robot_state_publisher", executable="robot_state_publisher", output="screen",
             parameters=[{"robot_description": robot_description, "use_sim_time": use_sim_time, "publish_frequency": 30.0}]),
        Node(package="joint_state_publisher_gui", executable="joint_state_publisher_gui", condition=IfCondition(gui)),
        Node(package="rviz2", executable="rviz2", arguments=["-d", os.path.join(share, "rviz", "holodex.rviz")],
             parameters=[{"use_sim_time": use_sim_time}], condition=IfCondition(rviz)),
    ])
