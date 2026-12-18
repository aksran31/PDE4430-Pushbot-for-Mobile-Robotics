"""STEP 2 - Gazebo assessment_bay world + Webslinger on the start pad, with ros2_control.

    ros2 launch bay_pusher simulation.launch.py
    ros2 launch bay_pusher simulation.launch.py rviz:=false
    ros2 launch bay_pusher simulation.launch.py render_engine:=ogre2     # native Ubuntu / good GPU
    ros2 launch bay_pusher simulation.launch.py layout:=random            # objects somewhere new
    ros2 launch bay_pusher simulation.launch.py spawn_objects:=false      # empty arena (for a clean SLAM map)
    ros2 launch bay_pusher simulation.launch.py slam:=false               # no SLAM: autopilot uses odometry
    ros2 launch bay_pusher simulation.launch.py camera_lite:=true         # lighter camera: faster simulation
    ros2 launch bay_pusher simulation.launch.py headless:=true            # no Gazebo window: watch in RViz

Then, in a second terminal (keyboard: drive + web cage):
    ros2 run bay_pusher spidey_console

What starts, in order:
  1. Gazebo with the assessment_bay world (the world package also spawns the 3 objects after 5 s)
  2. robot_state_publisher - URDF -> /robot_description + TF of every link
  3. ros_gz_sim create      - reads /robot_description and builds the robot in Gazebo on the start pad
                              (x 0, y -2.6, facing +y = yaw 1.5708, every joint at 0 = stowed)
  4. once the robot exists: controller spawners for
       joint_state_broadcaster  (/joint_states)
       diff_drive_controller    (/cmd_vel in, /odom out - remapped from /diff_drive_controller/...)
       cage_controller          (/cage_controller/commands in)
       wing_controller          (/wing_controller/commands in: the side web wings)
  5. ros_gz_bridge          - clock, LiDAR and camera from Gazebo to ROS (config/bridge.yaml)
  6. web_cage               - runs the cage safely: /web_cage/command in, /cage_controller/commands out
  7. object_detector        - camera -> where the objects and the yellow strip are (/webslinger/...)
  8. auto_pilot             - autonomous fetch + deliver, home, bay (/autopilot/command; console keys)
  9. scan_filter + slam_toolbox - SLAM map + drift-corrected robot pose (map -> odom), from the scan
                              without the robot's own cage
 10. RViz                   - robot, scan, camera with detections, object markers, SLAM map
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# Start pad from the assessment_bay README: centre (0, -2.6), robot faces +y (towards the bay)
PAD_X, PAD_Y, PAD_YAW = '0.0', '-2.6', '1.5708'


def generate_launch_description():
    pkg = get_package_share_directory('bay_pusher')
    world_pkg = get_package_share_directory('assessment_bay')

    xacro_file = os.path.join(pkg, 'urdf', 'webslinger.urdf.xacro')
    bridge_config = os.path.join(pkg, 'config', 'bridge.yaml')
    rviz_config = os.path.join(pkg, 'config', 'sim.rviz')
    robot_description = ParameterValue(Command(['xacro ', xacro_file, ' camera_lite:=',
                                                LaunchConfiguration('camera_lite')]), value_type=str)

    world = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(world_pkg, 'launch', 'assessment_bay.launch.py')),
        launch_arguments={'render_engine': LaunchConfiguration('render_engine'),
                          'layout': LaunchConfiguration('layout'),
                          'spawn_objects': LaunchConfiguration('spawn_objects'),
                          'headless': LaunchConfiguration('headless')}.items())

    robot_state_publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
        output='screen')

    spawn = Node(
        package='ros_gz_sim', executable='create',
        arguments=['-topic', 'robot_description', '-name', 'webslinger',
                   '-x', PAD_X, '-y', PAD_Y, '-z', '0.03', '-Y', PAD_YAW],
        output='screen')

    def spawner(name, *extra):
        return Node(package='controller_manager', executable='spawner',
                    arguments=[name, *extra], output='screen')

    controllers = [
        spawner('joint_state_broadcaster'),
        # the controller's own topic names are /diff_drive_controller/cmd_vel and .../odom;
        # remap them to the usual /cmd_vel and /odom
        spawner('diff_drive_controller', '--controller-ros-args',
                '-r /diff_drive_controller/cmd_vel:=/cmd_vel -r /diff_drive_controller/odom:=/odom'),
        spawner('cage_controller'),
        spawner('wing_controller'),
    ]
    # Controllers can only start once the robot (and so the controller_manager inside Gazebo) exists
    start_controllers = RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=controllers))

    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge',
        parameters=[{'config_file': bridge_config, 'use_sim_time': True}],
        output='screen')

    web_cage = Node(
        package='bay_pusher', executable='web_cage',
        parameters=[{'use_sim_time': True}], output='screen')

    perception = Node(
        package='bay_pusher', executable='object_detector',
        parameters=[{'use_sim_time': True}], output='screen')

    auto_pilot = Node(
        package='bay_pusher', executable='auto_pilot',
        parameters=[os.path.join(pkg, 'config', 'params.yaml'), {'use_sim_time': True}], output='screen')

    scan_filter = Node(
        package='bay_pusher', executable='scan_filter',
        parameters=[{'use_sim_time': True}], output='screen')

    # slam_toolbox (online async, as in course Session 2), with our parameter file.  In Jazzy it is a lifecycle
    # node; its own launch file configures and activates it.
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('slam_toolbox'), 'launch',
                                                   'online_async_launch.py')),
        launch_arguments={'slam_params_file': os.path.join(pkg, 'config', 'slam_params.yaml'),
                          'use_sim_time': 'true'}.items(),
        condition=IfCondition(LaunchConfiguration('slam')))

    rviz = Node(
        package='rviz2', executable='rviz2', arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')))

    return LaunchDescription([
        DeclareLaunchArgument('render_engine', default_value='ogre',
                              description='ogre (safe in WSL / virtual machines) or ogre2'),
        DeclareLaunchArgument('layout', default_value='fixed', description='object layout: fixed or random'),
        DeclareLaunchArgument('rviz', default_value='true', description='start RViz'),
        DeclareLaunchArgument('headless', default_value='false',
                              description='true = Gazebo without its window (watch in RViz): much faster under WSL'),
        DeclareLaunchArgument('camera_lite', default_value='false',
                              description='true = 320x240 camera at 5 Hz: less rendering, faster simulation'),
        DeclareLaunchArgument('slam', default_value='true',
                              description='run slam_toolbox: drift-corrected pose for the autopilot'),
        DeclareLaunchArgument('spawn_objects', default_value='true',
                              description='false = empty arena, for building a SLAM map'),
        world,
        robot_state_publisher,
        spawn,
        start_controllers,
        bridge,
        web_cage,
        perception,
        auto_pilot,
        scan_filter,
        slam,
        rviz,
    ])
