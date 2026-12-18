"""object_detector.py - ROS 2 node: camera image -> where the objects and the bay strip are.

    ros2 run bay_pusher object_detector        (simulation.launch.py starts it)

Topics
  subscribes  /camera/image                 sensor_msgs/Image        from the Gazebo camera (via ros_gz_bridge)
              /camera/camera_info           sensor_msgs/CameraInfo   focal length / image centre
  publishes   /webslinger/large_sphere      geometry_msgs/PointStamped   object centre, frame base_footprint
              /webslinger/small_sphere      geometry_msgs/PointStamped
              /webslinger/cylinder          geometry_msgs/PointStamped
              /webslinger/bay_strip         geometry_msgs/PoseStamped    strip centre on the floor + direction
              /webslinger/markers           visualization_msgs/MarkerArray   for RViz
              /webslinger/debug_image       sensor_msgs/Image        camera image with boxes + distances
              /webslinger/cargo_visible     std_msgs/String          objects seen right where a CAGED one sits
                                                                     (comma list; used to check the cage)

Only the robot's own camera is used: no Gazebo ground-truth topics (rule 1 of the brief).
Objects cut off by the image border are not published (their size-based range would be wrong), and the
strip is only published when it is seen whole (a cut-off strip gives a biased centre).
The image processing itself is in vision.py (unit-tested with synthetic images).
"""
import math

import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped, PoseStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

from bay_pusher import vision

OBJECT_NAMES = ('large_sphere', 'small_sphere', 'cylinder')
MARKER_COLOUR = {'large_sphere': (0.1, 0.3, 0.9), 'small_sphere': (0.9, 0.1, 0.1),
                 'cylinder': (0.1, 0.7, 0.2), 'bay_strip': (1.0, 0.8, 0.0)}


def image_to_bgr(msg):
    """sensor_msgs/Image -> OpenCV BGR array, without cv_bridge (one dependency fewer)."""
    channels = 4 if msg.encoding in ('rgba8', 'bgra8') else 3
    img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * channels]
    img = img.reshape(msg.height, msg.width, channels)[:, :, :3]
    return img[:, :, ::-1].copy() if msg.encoding.startswith('rgb') else img.copy()


def bgr_to_image(bgr, header):
    msg = Image()
    msg.header = header
    msg.height, msg.width = bgr.shape[:2]
    msg.encoding, msg.step = 'bgr8', bgr.shape[1] * 3
    msg.data = bgr.tobytes()
    return msg


class ObjectDetector(Node):
    def __init__(self):
        super().__init__('object_detector')
        self.declare_parameter('frame', 'base_footprint')
        self.declare_parameter('publish_debug_image', True)
        self.frame = self.get_parameter('frame').value
        self.camera = vision.CameraModel()          # defaults = the URDF camera; camera_info refines it
        self.got_info = False

        self.pubs = {n: self.create_publisher(PointStamped, f'/webslinger/{n}', 10) for n in OBJECT_NAMES}
        self.strip_pub = self.create_publisher(PoseStamped, '/webslinger/bay_strip', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/webslinger/markers', 10)
        self.debug_pub = self.create_publisher(Image, '/webslinger/debug_image', qos_profile_sensor_data)
        self.cargo_pub = self.create_publisher(String, '/webslinger/cargo_visible', 10)
        self.create_subscription(Image, '/camera/image', self.on_image, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, '/camera/camera_info', self.on_info, qos_profile_sensor_data)
        self.get_logger().info('object detector running: looking for blue / red / green objects and the yellow strip')

    def on_info(self, msg):
        if not self.got_info and msg.k[0] > 0:
            self.camera.set_intrinsics(msg.k[0], msg.k[4], msg.k[2], msg.k[5])
            self.camera.width, self.camera.height = msg.width, msg.height
            self.got_info = True
            self.get_logger().info(f'camera intrinsics: fx={msg.k[0]:.1f} cx={msg.k[2]:.1f} cy={msg.k[5]:.1f}')

    def on_image(self, msg):
        bgr = image_to_bgr(msg)
        blobs = vision.find_blobs(bgr)
        dets = {}
        for name, blob in blobs.items():
            if not vision.plausible(name, blob, self.camera):
                continue                     # wrong shape / size for this object: not it
            d = (self.camera.locate_on_floor(blob) if name == 'bay_strip'
                 else self.camera.locate_object(blob, vision.RADIUS[name]))
            if d is not None:
                dets[name] = d

        caged = vision.in_cage(blobs, self.camera)
        markers = MarkerArray()
        # an object in the cage: drawn IN the cage (it moves with the robot).  Its own distance can't be
        # trusted - it is cut off by the bottom of the image - so it gets no ordinary marker.
        for k, name in enumerate(caged):
            x, y, _ = vision.CAGE_SPOT[name]
            markers.markers.append(self.marker(10 + k, name, vision.Detection(name, x, y, 0.0, 0.0, True),
                                               msg.header.stamp))
        for i, (name, d) in enumerate(dets.items()):
            if name in caged:
                continue
            if name == 'bay_strip' and d.reliable:
                pose = PoseStamped()
                pose.header.stamp, pose.header.frame_id = msg.header.stamp, self.frame
                pose.pose.position.x, pose.pose.position.y = d.x, d.y
                pose.pose.orientation.z, pose.pose.orientation.w = math.sin(d.yaw / 2), math.cos(d.yaw / 2)
                self.strip_pub.publish(pose)
            elif name != 'bay_strip' and d.reliable:
                pt = PointStamped()
                pt.header.stamp, pt.header.frame_id = msg.header.stamp, self.frame
                pt.point.x, pt.point.y, pt.point.z = d.x, d.y, vision.RADIUS[name]
                self.pubs[name].publish(pt)
            markers.markers.append(self.marker(i, name, d, msg.header.stamp))
        if markers.markers:
            self.marker_pub.publish(markers)
        self.cargo_pub.publish(String(data=','.join(caged)))
        if self.get_parameter('publish_debug_image').value:
            self.debug_pub.publish(bgr_to_image(vision.draw_debug(bgr, blobs, dets), msg.header))

    def marker(self, i, name, d, stamp):
        m = Marker()
        m.header.stamp, m.header.frame_id = stamp, self.frame
        m.ns, m.id, m.action = 'webslinger', i, Marker.ADD
        m.lifetime.nanosec = 500_000_000                    # vanishes 0.5 s after the object is lost
        r, g, b = MARKER_COLOUR[name]
        m.color.r, m.color.g, m.color.b, m.color.a = r, g, b, 0.8
        m.pose.position.x, m.pose.position.y = d.x, d.y
        if name == 'bay_strip':
            m.type = Marker.CUBE
            m.scale.x, m.scale.y, m.scale.z = 0.1, 1.0, 0.01
            m.pose.orientation.z, m.pose.orientation.w = math.sin(d.yaw / 2), math.cos(d.yaw / 2)
        else:
            rad = vision.RADIUS[name]
            m.type = Marker.CYLINDER if name == 'cylinder' else Marker.SPHERE
            height = 0.4 if name == 'cylinder' else 2 * rad
            m.scale.x = m.scale.y = 2 * rad
            m.scale.z = height
            m.pose.position.z = height / 2
            m.pose.orientation.w = 1.0
        return m


def main(args=None):
    rclpy.init(args=args)
    node = ObjectDetector()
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
