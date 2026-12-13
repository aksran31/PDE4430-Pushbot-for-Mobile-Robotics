"""STEP 1 - view the Webslinger robot model in RViz (no Gazebo, no physics).

    ros2 launch bay_pusher display.launch.py

What starts:
  * robot_state_publisher      reads the URDF (expanded by xacro) and publishes the TF tree
                               (where every link is) from the joint values it receives on /joint_states
  * joint_state_publisher_gui  a window with one slider per moving joint -> publishes /joint_states,
                               so you can slide the boom out and drop the gate by hand
  * rviz2                      draws the robot (RobotModel display) and its frames (TF display)

Use it every time you edit the URDF: rebuild, relaunch, look.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('bay_pusher')
    xacro_file = os.path.join(pkg, 'urdf', 'webslinger.urdf.xacro')
    rviz_config = os.path.join(pkg, 'config', 'display.rviz')
    gui = LaunchConfiguration('gui')

    # xacro runs at launch time: it expands macros/properties into a plain URDF string
    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='Show the joint slider window'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description}], output='screen'),
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui',
             condition=IfCondition(gui)),
        Node(package='joint_state_publisher', executable='joint_state_publisher',
             condition=UnlessCondition(gui)),
        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_config]),
    ])
