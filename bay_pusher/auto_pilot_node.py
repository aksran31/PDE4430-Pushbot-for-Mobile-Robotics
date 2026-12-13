"""auto_pilot_node.py - ROS 2 node: the robot's autonomous behaviours + the cargo check.

    ros2 run bay_pusher auto_pilot --ros-args --params-file config/params.yaml   (simulation.launch.py does this)

Commands on /autopilot/command (std_msgs/String) - spidey_console keys 1-5 and 0 send these:
    deliver_small | deliver_large | deliver_cylinder   find it, cage it, carry it into the bay, release, back out
    deliver_all                                        all three (big sphere first, so they all fit)
    fetch_small | fetch_large | fetch_cylinder         only find + cage it (you drive it to the bay)
    go_bay                                             drive to the bay entrance and face it
    go_home                                            drive back to the start pad and face the way it started
    cancel                                             stop now

Topics
  subscribes  /odom                     nav_msgs/Odometry          fallback pose if SLAM is not running
              TF map -> base_footprint                             pose from SLAM (slam_toolbox), preferred
              /scan                     sensor_msgs/LaserScan      obstacles; is the caged object still there?
              /webslinger/<object>      geometry_msgs/PointStamped camera sightings (object_detector)
              /webslinger/bay_strip     geometry_msgs/PoseStamped  the whole yellow strip seen: nudges the bay
              /webslinger/cargo_visible std_msgs/String            camera: objects seen where a caged one sits
              /web_cage/state           std_msgs/String            cage closed / open / blocked
              /imu                      sensor_msgs/Imu            tilt guard: leaning > 12 deg -> stop + lift net
  publishes   /cmd_vel                  geometry_msgs/TwistStamped ONLY while a behaviour is running
              /web_cage/command         std_msgs/String            cage_small / cage_large / release / stow
              /autopilot/state          std_msgs/String            "RUNNING deliver large_sphere: STAGE | ..."
              /webslinger/cargo         std_msgs/String            "OK large_sphere" / "LOST large_sphere" / "EMPTY"

The behaviours are in autopilot.py, tested in a simulated copy of the arena (test/test_autopilot.py).
The bay and the look-out points come from the map in config/params.yaml (static walls, like a SLAM map);
the objects are only ever found with the camera.
"""
import math

import rclpy
from geometry_msgs.msg import PointStamped, PoseStamped, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from bay_pusher.autopilot import (DONE, FAILED, TILT_LIMIT, Bay, FetchController, GoPlace, Mission,
                                  cargo_present, tilt_angle, world_to_map)

TARGETS = {'small': 'small_sphere', 'large': 'large_sphere', 'cylinder': 'cylinder'}
CAGED_WHAT = {'CAGED_LARGE': ('large_sphere',), 'CAGED_SMALL': ('small_sphere', 'cylinder')}


class AutoPilot(Node):
    def __init__(self):
        super().__init__('auto_pilot')
        self.declare_parameter('rate', 20.0)
        self.declare_parameter('start_pose_world', [0.0, -2.6, 1.5708])
        self.declare_parameter('bay_opening_world', [0.0, 1.6])
        self.declare_parameter('bay_heading_world', 1.5708)
        self.declare_parameter('lookouts_world', [0.0, -1.0, 2.6, -1.0, 2.6, 1.0, 0.0, 0.3, -2.4, 1.6, -2.5, -0.8])
        self.declare_parameter('lidar_x', -0.08)
        self.declare_parameter('use_slam_pose', True)
        start = self.get_parameter('start_pose_world').value
        self.bay = Bay.from_world(start, self.get_parameter('bay_opening_world').value,
                                  self.get_parameter('bay_heading_world').value)
        flat = self.get_parameter('lookouts_world').value
        self.lookouts = [world_to_map(start, (flat[i], flat[i + 1])) for i in range(0, len(flat) - 1, 2)]
        self.lidar_x = self.get_parameter('lidar_x').value
        self.use_slam = self.get_parameter('use_slam_pose').value

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.odom_pose = None
        self.frame = 'odom'             # becomes 'map' once SLAM's map -> base_footprint is available
        self.points = []
        self.cage_state = ''
        self.cam_cargo = []
        self.cargo = 'EMPTY'
        self.job = None
        self.last_state = None
        self.last_cargo = None

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.cmd_pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.cage_pub = self.create_publisher(String, '/web_cage/command', 10)
        self.state_pub = self.create_publisher(String, '/autopilot/state', latched)
        self.cargo_pub = self.create_publisher(String, '/webslinger/cargo', latched)
        self.create_subscription(String, '/autopilot/command', self.on_command, 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(String, '/web_cage/state', self.on_cage_state, latched)
        self.create_subscription(PoseStamped, '/webslinger/bay_strip', self.on_strip, 10)
        self.create_subscription(String, '/webslinger/cargo_visible', self.on_cam_cargo, 10)
        self.create_subscription(Imu, '/imu', self.on_imu, qos_profile_sensor_data)
        self.tilted = False
        for name in TARGETS.values():
            self.create_subscription(PointStamped, f'/webslinger/{name}',
                                     lambda msg, n=name: self.on_sighting(n, msg), 10)
        self.create_timer(1.0 / self.get_parameter('rate').value, self.tick)
        self.create_timer(0.5, self.check_cargo)
        self.publish_state('IDLE | ready')
        o = self.bay.opening
        self.get_logger().info(f'bay opening in the map frame: ({o[0]:.2f}, {o[1]:.2f}); '
                               f'{len(self.lookouts)} look-out points')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # ------------------------------------------------------------------ pose
    @property
    def pose(self):
        """Robot pose in the map frame (SLAM) if available, otherwise in the odom frame."""
        if self.use_slam:
            try:
                t = self.tf_buffer.lookup_transform('map', 'base_footprint', Time(), Duration(seconds=0.0))
                q = t.transform.rotation
                yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
                if self.frame != 'map':
                    self.frame = 'map'
                    self.get_logger().info('using the SLAM map pose (drift-corrected)')
                return (t.transform.translation.x, t.transform.translation.y, yaw)
            except TransformException:
                pass
        return self.odom_pose

    # ------------------------------------------------------------------ inputs
    def on_odom(self, msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.odom_pose = (msg.pose.pose.position.x, msg.pose.pose.position.y, yaw)

    def on_scan(self, msg):
        pts, a = [], msg.angle_min
        for r in msg.ranges:
            if msg.range_min < r < min(msg.range_max, 4.0):
                pts.append((self.lidar_x + r * math.cos(a), r * math.sin(a)))
            a += msg.angle_increment
        self.points = pts

    def on_cage_state(self, msg):
        self.cage_state = msg.data

    def on_imu(self, msg):
        """Tilt guard: if the robot leans past TILT_LIMIT, stop everything and lift the net (a net pressing on
        something has been the usual cause of tipping).  Re-arms once it is level again."""
        q = msg.orientation
        tilt = tilt_angle(q.x, q.y, q.z, q.w)
        if tilt > TILT_LIMIT and not self.tilted:
            self.tilted = True
            self.job = None
            self.send(0.0, 0.0)
            self.cage_pub.publish(String(data='release'))
            self.publish_state(f'TILT | robot leaning {math.degrees(tilt):.0f} deg: stopped and lifted the net')
            self.get_logger().error(f'TILT GUARD: {math.degrees(tilt):.0f} deg')
        elif tilt < TILT_LIMIT * 0.5 and self.tilted:
            self.tilted = False
            self.publish_state('IDLE | level again')

    def on_cam_cargo(self, msg):
        self.cam_cargo = [n for n in msg.data.split(',') if n]

    def on_sighting(self, name, msg):
        pose = self.pose
        if pose is None or self.job is None:
            return
        rel = (msg.point.x, msg.point.y)
        if isinstance(self.job, Mission):
            self.job.observe_object(name, pose, rel, self.now())
        elif isinstance(self.job, FetchController) and self.job.target == name:
            self.job.observe(pose, rel, self.now())

    def on_strip(self, msg):
        pose = self.pose
        if pose is not None:
            self.bay.observe_strip(pose, (msg.pose.position.x, msg.pose.position.y))

    # ------------------------------------------------------------------ cargo check
    def caged_object(self):
        """Which object should be in the cage now (from the running job, else from the cage state)."""
        if isinstance(self.job, Mission) and self.job.carrying:
            return self.job.carrying
        kind = self.cage_state.split(' ')[0]
        if kind in CAGED_WHAT:
            seen = [n for n in CAGED_WHAT[kind] if cargo_present(n, self.points, self.cam_cargo)]
            return seen[0] if seen else CAGED_WHAT[kind][0]
        return None

    def check_cargo(self):
        """Publish whether the cage really holds its object (works for manual driving too)."""
        what = self.caged_object()
        if what is None:
            self.cargo = 'EMPTY'
        elif self.cage_state.startswith('CAGED') or isinstance(self.job, Mission):
            self.cargo = 'OK' if cargo_present(what, self.points, self.cam_cargo) else 'LOST'
        text = self.cargo if what is None else f'{self.cargo} {what}'
        if text != self.last_cargo:
            self.cargo_pub.publish(String(data=text))
            if self.cargo == 'LOST':
                self.get_logger().warn(f'cargo check: the {what} is NOT in the cage')
            self.last_cargo = text

    # ------------------------------------------------------------------ commands
    def on_command(self, msg):
        cmd = msg.data.strip().lower()
        if cmd == 'cancel':
            if self.job is not None:
                self.job = None
                self.send(0.0, 0.0)
                self.publish_state('CANCELLED | driver took over')
            return
        if self.pose is None:
            self.get_logger().warn('no pose yet - is the simulation running?')
            return
        verb, _, what = cmd.partition('_')
        if verb == 'fetch' and what in TARGETS:
            self.job = FetchController(TARGETS[what], lookouts=self.lookouts)
        elif cmd == 'deliver_all':
            todo = [n for n in TARGETS.values() if n not in self.bay.contents]
            self.job = Mission(todo, self.bay, lookouts=self.lookouts)
        elif verb == 'deliver' and what in TARGETS:
            problem = self.bay.parking_problem(TARGETS[what])
            if problem:
                self.publish_state(f'REFUSED | {problem}')
                return
            self.job = Mission([TARGETS[what]], self.bay, lookouts=self.lookouts)
        elif cmd == 'go_bay':
            self.job = GoPlace('bay entrance', self.bay.point(-1.3), self.bay.heading)
        elif cmd == 'go_home':
            self.job = GoPlace('start pad', (0.0, 0.0), 0.0)
        else:
            self.get_logger().warn(f'unknown command "{cmd}"')
            return
        self.get_logger().info(f'{cmd}: started (pose frame: {self.frame})')

    # ------------------------------------------------------------------ control loop
    def tick(self):
        pose = self.pose
        if self.job is None or pose is None:
            return
        lin, ang, cage_cmd = self.job.step(pose, self.now(), self.cage_state, self.points, self.cargo)
        if cage_cmd:
            self.cage_pub.publish(String(data=cage_cmd))
        self.send(lin, ang)
        if isinstance(self.job, Mission):
            phase = self.job.phase
        elif isinstance(self.job, FetchController):
            phase = f'fetch {self.job.target}: {self.job.state}'
        else:
            phase = f'go: {self.job.state}'
        if self.job.state in (DONE, FAILED):
            self.send(0.0, 0.0)
            self.publish_state(f'{self.job.state} | {self.job.message}')
            self.job = None
        else:
            self.publish_state(f'RUNNING {phase} | {self.job.message}')

    def send(self, lin, ang):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_footprint'
        msg.twist.linear.x, msg.twist.angular.z = float(lin), float(ang)
        self.cmd_pub.publish(msg)

    def publish_state(self, text):
        if text != self.last_state:
            self.state_pub.publish(String(data=text))
            self.get_logger().info(f'autopilot: {text}')
            self.last_state = text


def main(args=None):
    rclpy.init(args=args)
    node = AutoPilot()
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
