"""auto_pilot_node.py - ROS 2 node: the robot's autonomous behaviours + the cargo check.

    ros2 run bay_pusher auto_pilot --ros-args --params-file config/params.yaml   (simulation.launch.py does this)

Commands on /autopilot/command (std_msgs/String) - spidey_console keys 1-5 and 0 send these:
    deliver_small | deliver_large | deliver_cylinder   find it, cage it, carry it into the bay, release, back out
    deliver_all                                        all three (big sphere first, so they all fit)
    fetch_small | fetch_large | fetch_cylinder         only find + cage it (you drive it to the bay)
    go_bay                                             drive to the bay entrance and face it
    go_home                                            drive back to the start pad and face the way it started
    cancel                                             stop now
    forget                                             the objects were moved (console X): forget where they
                                                       were and what is in the bay

Clicks in RViz (toolbar):
    2D Goal Pose   click + drag on the floor   -> drive there and face the arrow
    Publish Point  click on an object marker   -> deliver that object to the bay
                   click anywhere else         -> drive there

Topics
  subscribes  /odom                     nav_msgs/Odometry          fallback pose if SLAM is not running
              TF map -> base_footprint                             pose from SLAM (slam_toolbox), preferred
              /scan                     sensor_msgs/LaserScan      obstacles; is the caged object still there?
              /webslinger/<object>      geometry_msgs/PointStamped camera sightings (object_detector)
              /webslinger/bay_strip     geometry_msgs/PoseStamped  the whole yellow strip seen: nudges the bay
              /webslinger/cargo_visible std_msgs/String            camera: objects seen where a caged one sits
              /web_cage/state           std_msgs/String            cage closed / open / blocked
              /imu                      sensor_msgs/Imu            tilt guard: leaning > 15 deg for 0.5 s -> stop
              /goal_pose                geometry_msgs/PoseStamped  RViz "2D Goal Pose": go there
              /clicked_point            geometry_msgs/PointStamped RViz "Publish Point": deliver object / go there
  publishes   /cmd_vel                  geometry_msgs/TwistStamped ONLY while a behaviour is running
              /web_cage/command         std_msgs/String            cage_small / cage_large / release / stow
              /autopilot/state          std_msgs/String            "RUNNING deliver large_sphere: STAGE | ..."
              /webslinger/cargo         std_msgs/String            "OK large_sphere" / "OK (camera) large_sphere" / "NOT SEEN ..." / "EMPTY"
                                                                   (information only - never makes it let go)
              /autopilot/known_objects  visualization_msgs/MarkerArray  where each object was last seen (click it)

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
from visualization_msgs.msg import Marker, MarkerArray

# v11n: OFF.  After a reset slam_toolbox can start the new map where the robot IS, not at the start pad, which
# moved the bay estimate (anchored to the start pad) to the wrong place: after a shuffle the robot carried the
# objects to where it thought the bay was and found no walls.  Shuffling without a reset worked (e28eb97).
RESET_SLAM_ON_SHUFFLE = False

try:                                    # SLAM map reset after a shuffle (slam_toolbox's /slam_toolbox/reset)
    from slam_toolbox.srv import Reset as SlamReset
except ImportError:                     # slam_toolbox not installed: shuffles just don't reset the map
    SlamReset = None

from bay_pusher.autopilot import (DONE, FAILED, TILT_LIMIT, Bay, FetchController, GoPlace, Mission,
                                  cargo_present, cargo_status, pick_clicked_object, tilt_angle, to_map,
                                  world_to_map)

TARGETS = {'small': 'small_sphere', 'large': 'large_sphere', 'cylinder': 'cylinder'}
MARKER = {'large_sphere': (Marker.SPHERE, 0.6, 0.6, (0.1, 0.3, 1.0)),
          'small_sphere': (Marker.SPHERE, 0.2, 0.2, (1.0, 0.15, 0.15)),
          'cylinder': (Marker.CYLINDER, 0.2, 0.4, (0.1, 0.9, 0.2))}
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
        self.slam_reset = None           # /slam_toolbox/reset client, made on the first shuffle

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
        self._tilt_since = None
        self.known = {}                 # name -> (x, y) where the camera last saw it, in self.frame
        self.known_pub = self.create_publisher(MarkerArray, '/autopilot/known_objects', 10)
        self.create_subscription(PoseStamped, '/goal_pose', self.on_goal_pose, 10)
        self.create_subscription(PointStamped, '/clicked_point', self.on_clicked_point, 10)
        self.create_timer(0.5, self.publish_known)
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
                    self.known = {}             # remembered in the old frame: forget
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
        now = self.now()
        if tilt > TILT_LIMIT:
            self._tilt_since = self._tilt_since if self._tilt_since is not None else now
        else:
            self._tilt_since = None
        # a steady lean (not one bump), and it only STOPS: lifting the net would just drop the object
        if self._tilt_since is not None and now - self._tilt_since > 0.5 and not self.tilted:
            self.tilted = True
            self.job = None
            self.send(0.0, 0.0)
            self.publish_state(f'TILT | robot leaning {math.degrees(tilt):.0f} deg: stopped')
            self.get_logger().error(f'TILT GUARD: {math.degrees(tilt):.0f} deg')
        elif tilt < TILT_LIMIT * 0.5 and self.tilted:
            self.tilted = False
            self.publish_state('IDLE | level again')

    def on_cam_cargo(self, msg):
        self.cam_cargo = [n for n in msg.data.split(',') if n]

    def on_sighting(self, name, msg):
        pose = self.pose
        if pose is None:
            return
        rel = (msg.point.x, msg.point.y)
        if name != self.carried():
            self.known[name] = to_map(pose, rel)
            if self.bay.outside_after_all(name, self.known[name]):
                self.get_logger().warn(f'the {name.replace("_", " ")} is outside the bay after all: '
                                       'it can be delivered again')
        if self.job is None:
            return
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
            self.cargo = cargo_status(what, self.points, self.cam_cargo)   # lost = LiDAR AND camera lost it
        text = self.cargo if what is None else f'{self.cargo} {what}'
        if text != self.last_cargo:
            self.cargo_pub.publish(String(data=text))
            if self.cargo == 'NOT SEEN':
                self.get_logger().info(f'cargo check: cannot see the {what} in the cage right now')
            self.last_cargo = text

    # ------------------------------------------------------------------ clicks in RViz
    def carried(self):
        """The object in the cage right now (its marker should not stay behind on the floor)."""
        return self.job.carrying if isinstance(self.job, Mission) else None

    def to_my_frame(self, header, x, y):
        """A clicked point (in RViz's fixed frame) -> the frame the robot's pose is in.  None if no TF yet."""
        src = header.frame_id or self.frame
        if src == self.frame:
            return x, y
        try:
            t = self.tf_buffer.lookup_transform(self.frame, src, Time(), Duration(seconds=0.2))
        except TransformException as e:
            self.get_logger().warn(f'cannot use the click: no transform {src} -> {self.frame} ({e})')
            return None
        q, tr = t.transform.rotation, t.transform.translation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return to_map((tr.x, tr.y, yaw), (x, y))

    def on_goal_pose(self, msg):
        """RViz "2D Goal Pose": drive to the point and face the arrow."""
        p = self.to_my_frame(msg.header, msg.pose.position.x, msg.pose.position.y)
        if p is None or self.pose is None or self.tilted:
            return
        q = msg.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        if msg.header.frame_id and msg.header.frame_id != self.frame:      # the arrow, turned into my frame
            yaw += self.pose_frame_offset(msg.header.frame_id)
        self.job = GoPlace('clicked point', p, yaw)
        self.get_logger().info(f'2D Goal Pose: going to ({p[0]:.2f}, {p[1]:.2f})')

    def pose_frame_offset(self, src):
        try:
            q = self.tf_buffer.lookup_transform(self.frame, src, Time()).transform.rotation
            return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        except TransformException:
            return 0.0

    def on_clicked_point(self, msg):
        """RViz "Publish Point": on an object marker -> deliver it; anywhere else -> drive there."""
        p = self.to_my_frame(msg.header, msg.point.x, msg.point.y)
        if p is None or self.pose is None or self.tilted:
            return
        name = pick_clicked_object(p, self.known)
        if name is None:
            self.job = GoPlace('clicked point', p, None)
            self.get_logger().info(f'clicked the floor: going to ({p[0]:.2f}, {p[1]:.2f})')
            return
        self.forget_delivery(name)            # clicked it: the driver can see it is not in the bay
        problem = self.bay.parking_problem(name)
        if problem:
            self.publish_state(f'REFUSED | {problem}')
            return
        self.job = Mission([name], self.bay, lookouts=self.lookouts, hint=self.known[name])
        self.get_logger().info(f'clicked the {name.replace("_", " ")}: delivering it')

    def forget_delivery(self, name):
        """The driver asked for ``name`` by key or click: if it was recorded as delivered, that was wrong
        (e.g. it fell out unseen) - forget it, so the request is not refused with "already in the bay".
        It is still never fetched from INSIDE the bay (those sightings are ignored)."""
        if name in self.bay.contents:
            self.bay.contents.remove(name)
            self.get_logger().info(f'the {name.replace("_", " ")} was recorded as in the bay: asked for it '
                                   'again, so trying again')

    def restart_slam_map(self):
        """After a shuffle the SLAM map still holds the big sphere and the cylinder at their OLD places (the
        LiDAR plane, 0.37 m, cuts both).  The scans no longer match the map, SLAM's pose can jump, and then
        the bay and the objects all seem to be in the wrong place.  So: start a fresh map.  slam_toolbox
        places the first scan of the new map at the odometry pose, so the map frame lines up with the start
        pad again, as at launch, and the bay (anchored to the start pad) stays where it is.  The bay estimate
        goes back to the map's bay; the LiDAR walls correct the little odometry drift (up to 0.4 m)."""
        if not RESET_SLAM_ON_SHUFFLE or not self.use_slam or SlamReset is None:
            return False
        if self.slam_reset is None:
            self.slam_reset = self.create_client(SlamReset, '/slam_toolbox/reset')
        if not self.slam_reset.service_is_ready():
            self.get_logger().warn('no /slam_toolbox/reset service: SLAM map kept (it may get confused)')
            return False
        self.slam_reset.call_async(SlamReset.Request())
        self.bay.opening, self.bay.heading = tuple(self.bay.map_opening), self.bay.map_heading
        self.get_logger().info('objects shuffled: SLAM map restarted')
        return True

    def publish_known(self):
        """Markers where each object was last seen - something to click on in RViz."""
        out, stamp = MarkerArray(), self.get_clock().now().to_msg()
        for i, name in enumerate(TARGETS.values()):
            m = Marker()
            m.header.stamp, m.header.frame_id = stamp, self.frame
            m.ns, m.id = 'known_objects', i
            if name not in self.known or name == self.carried():
                m.action = Marker.DELETE
            else:
                kind, d, h, (r, g, b) = MARKER[name]
                m.type, m.action = kind, Marker.ADD
                m.pose.position.x, m.pose.position.y = self.known[name]
                m.pose.position.z, m.pose.orientation.w = h / 2, 1.0
                m.scale.x, m.scale.y, m.scale.z = d, d, h
                m.color.r, m.color.g, m.color.b, m.color.a = r, g, b, 0.5
            out.markers.append(m)
        self.known_pub.publish(out)

    # ------------------------------------------------------------------ commands
    def on_command(self, msg):
        cmd = msg.data.strip().lower()
        if cmd == 'cancel':
            if self.job is not None:
                self.job = None
                self.send(0.0, 0.0)
                self.publish_state('CANCELLED | driver took over')
            return
        if cmd == 'forget':
            self.job = None
            self.send(0.0, 0.0)
            self.bay.contents, self.known = [], {}
            restarted = self.restart_slam_map()
            self.publish_state('IDLE | objects shuffled: forgot where they were'
                               + ('; SLAM map restarted' if restarted else ''))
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
            self.forget_delivery(TARGETS[what])  # asked for it by name: the driver knows it is not in the bay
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
