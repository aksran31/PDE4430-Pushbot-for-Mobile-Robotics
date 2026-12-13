"""web_cage_node.py - ROS 2 node that runs the web cage (boom + drop gate).

    ros2 run bay_pusher web_cage          (simulation.launch.py starts it for you)

Topics
  subscribes  /joint_states            sensor_msgs/JointState     where boom_1, boom_2, gate are now
              /web_cage/command        std_msgs/String            cage_small | cage_large | release | stow
  publishes   /cage_controller/commands std_msgs/Float64MultiArray [boom_1, boom_2, gate] targets (m)
              /web_cage/state          std_msgs/String            e.g. "CAGED_LARGE | done"

Try it by hand:
    ros2 topic pub --once /web_cage/command std_msgs/msg/String "{data: cage_large}"
    ros2 topic echo /web_cage/state

All decisions (step order, stall and timeout checks) are in cage_sequencer.py; this file only moves
data between ROS and the sequencer.
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String

from bay_pusher.cage_sequencer import CageSequencer

CAGE_JOINTS = ('boom_1_joint', 'boom_2_joint', 'gate_joint')   # order expected by cage_controller


class WebCageNode(Node):
    """Bridges /web_cage/command and /joint_states to the cage sequencer and the cage controller."""

    def __init__(self):
        super().__init__('web_cage')
        self.declare_parameter('tolerance', 0.01)     # m
        self.declare_parameter('stall_time', 0.8)     # s
        self.declare_parameter('timeout', 10.0)       # s
        self.declare_parameter('rate', 20.0)          # Hz

        self.seq = CageSequencer(tolerance=self.get_parameter('tolerance').value,
                                 stall_time=self.get_parameter('stall_time').value,
                                 timeout=self.get_parameter('timeout').value)
        self.pos = None                 # latest (b1, b2, gate) from /joint_states
        self.sent = None                # last target published (publish only when it changes)
        self.last_state = None

        # "latched" state topic: a console that starts later still gets the current state
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.cmd_pub = self.create_publisher(Float64MultiArray, '/cage_controller/commands', 10)
        self.state_pub = self.create_publisher(String, '/web_cage/state', latched)
        self.create_subscription(JointState, '/joint_states', self.on_joint_states, 10)
        self.create_subscription(String, '/web_cage/command', self.on_command, 10)
        self.create_timer(1.0 / self.get_parameter('rate').value, self.tick)
        self.get_logger().info('web cage ready: send cage_small | cage_large | release | stow '
                               'on /web_cage/command')

    def now(self):
        """Seconds of (simulation) time."""
        return self.get_clock().now().nanoseconds * 1e-9

    def on_joint_states(self, msg):
        """Pick the three cage joints out of /joint_states (it also contains the wheels)."""
        values = dict(zip(msg.name, msg.position))
        if all(j in values for j in CAGE_JOINTS):
            self.pos = tuple(values[j] for j in CAGE_JOINTS)

    def on_command(self, msg):
        action = msg.data.strip().lower()
        ok, text = self.seq.request(action, self.pos, self.now())
        # NB: rclpy does not allow one source line to log at two different levels, so INFO and WARN
        # each get their own line here.
        if ok:
            self.get_logger().info(text)
        else:
            self.get_logger().warn(text)
        self.tick()

    def tick(self):
        """Advance the sequencer, publish a new target if it changed, publish state changes."""
        target = self.seq.update(self.pos, self.now())
        if target is not None and target != self.sent:
            self.cmd_pub.publish(Float64MultiArray(data=[float(v) for v in target]))
            self.sent = target
        state = f'{self.seq.state} | {self.seq.message}'
        if state != self.last_state:
            self.state_pub.publish(String(data=state))
            if self.seq.state in ('BLOCKED', 'STUCK'):
                self.get_logger().warn(f'cage: {state}')
            else:
                self.get_logger().info(f'cage: {state}')
            self.last_state = state


def main(args=None):
    rclpy.init(args=args)
    node = WebCageNode()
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
