"""scan_filter.py - remove the robot's own cage (and whatever is in it) from the LiDAR scan, for SLAM.

    ros2 run bay_pusher scan_filter        (simulation.launch.py starts it)

  subscribes  /scan            sensor_msgs/LaserScan
  publishes   /scan_filtered   sensor_msgs/LaserScan   same scan, with the box in front of the robot cleared

Why: with an object caged, the LiDAR sees that object and the web net straight ahead, moving WITH the robot.
SLAM would take them for walls that follow the robot around, which spoils its scan matching (and so the
robot's position).  Readings inside the box are replaced by "no return" (inf).
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

# the box (robot frame, metres) the cage and a caged object can occupy, seen from the LiDAR at x = -0.08
BOX_X = (0.0, 0.90)
BOX_HALF_Y = 0.38


def self_points(ranges, angle_min, angle_inc, lidar_x=-0.08):
    """Indices of readings that fall inside the cage box."""
    out = []
    for i, r in enumerate(ranges):
        if not math.isfinite(r):
            continue
        a = angle_min + i * angle_inc
        x, y = lidar_x + r * math.cos(a), r * math.sin(a)
        if BOX_X[0] <= x <= BOX_X[1] and abs(y) <= BOX_HALF_Y:
            out.append(i)
    return out


class ScanFilter(Node):
    def __init__(self):
        super().__init__('scan_filter')
        self.declare_parameter('lidar_x', -0.08)
        self.lidar_x = self.get_parameter('lidar_x').value
        self.pub = self.create_publisher(LaserScan, '/scan_filtered', qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)

    def on_scan(self, msg):
        ranges = list(msg.ranges)
        for i in self_points(ranges, msg.angle_min, msg.angle_increment, self.lidar_x):
            ranges[i] = float('inf')
        msg.ranges = ranges
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = ScanFilter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
