"""HoloDex in Gazebo Harmonic with the real robot's ROS 2 interface.

  ros2 launch holodex_gazebo sim.launch.py                      # GUI + RViz
  ros2 launch holodex_gazebo sim.launch.py headless:=true rviz:=false
  ros2 launch holodex_gazebo sim.launch.py ground_truth_tf:=false   # when running the EKF from holodex_bringup

Then drive it:  ros2 run teleop_twist_keyboard teleop_twist_keyboard   (Shift+J / Shift+L strafe)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    gz_share = get_package_share_directory("holodex_gazebo")
    desc_share = get_package_share_directory("holodex_description")
    world = LaunchConfiguration("world")
    headless = LaunchConfiguration("headless")
    resource_path = os.pathsep.join([os.path.join(gz_share, "models"), os.path.dirname(desc_share),
                                     os.environ.get("GZ_SIM_RESOURCE_PATH", "")])
    gz_args = PythonExpression(["'-r -s --headless-rendering ' if '", headless, "' == 'true' else '-r '"])
    robot_description = ParameterValue(Command(["xacro ", os.path.join(desc_share, "urdf", "holodex.urdf.xacro")]), value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument("world", default_value=os.path.join(gz_share, "worlds", "holodex_lab.sdf")),
        DeclareLaunchArgument("headless", default_value="false"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("ground_truth_tf", default_value="true"),
        SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", resource_path),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py")),
            launch_arguments={"gz_args": [gz_args, world]}.items()),
        Node(package="ros_gz_bridge", executable="parameter_bridge", output="screen",
             parameters=[{"config_file": os.path.join(gz_share, "config", "bridge.yaml"), "use_sim_time": True}]),
        Node(package="robot_state_publisher", executable="robot_state_publisher", output="screen",
             parameters=[{"robot_description": robot_description, "use_sim_time": True}]),
        Node(package="holodex_gazebo", executable="firmware_emulator.py", output="screen",
             parameters=[{"use_sim_time": True, "publish_ground_truth_tf": LaunchConfiguration("ground_truth_tf")}]),
        Node(package="rviz2", executable="rviz2", condition=IfCondition(LaunchConfiguration("rviz")),
             arguments=["-d", os.path.join(desc_share, "rviz", "holodex.rviz")], parameters=[{"use_sim_time": True}]),
    ])
