"""Build a map of the assessment arena with slam_toolbox (online, asynchronous), as in course Session 2.

1. Empty arena (objects would be baked into the map as walls), cage tucked, SLAM started here instead:
       ros2 launch bay_pusher simulation.launch.py spawn_objects:=false slam:=false
2. Second terminal:
       ros2 launch bay_pusher slam.launch.py
   (simulation.launch.py also runs SLAM by default, slam:=true, so the autopilot gets a drift-corrected pose;
    this file is for building a clean map to save.)
3. Third terminal: drive slowly round the whole arena (and round the bay) with
       ros2 run bay_pusher spidey_console
   The map grows in RViz (display "SLAM map", fixed frame "map" if you want to see it settle).
4. Save it into the package:
       cd ~/ros2_ws/src/PDE4430-Pushbot-for-Mobile-Robotics/maps
       ros2 run nav2_map_server map_saver_cli -f assessment_bay

What it gives you: the map -> odom transform (where the robot really is, correcting wheel-odometry
drift) and /map, an occupancy grid of walls, obstacles and the bay.  That is the information an
autonomous "deliver to the bay" behaviour needs.

In Jazzy, slam_toolbox is a lifecycle node: it must be configured and then activated before it does
anything.  slam_toolbox's own launch file does this, so we include it and only pass our parameter file.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    pkg = get_package_share_directory('bay_pusher')
    slam_pkg = get_package_share_directory('slam_toolbox')

    return LaunchDescription([
        DeclareLaunchArgument('params_file',
                              default_value=os.path.join(pkg, 'config', 'slam_params.yaml'),
                              description='slam_toolbox parameter file'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(slam_pkg, 'launch', 'online_async_launch.py')),
            launch_arguments={'slam_params_file': LaunchConfiguration('params_file'),
                              'use_sim_time': 'true'}.items(),
        ),
    ])
