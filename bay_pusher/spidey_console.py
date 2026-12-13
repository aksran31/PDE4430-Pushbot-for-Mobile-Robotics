"""spidey_console.py - keyboard console: drive Webslinger and work the web cage from one terminal.

    ros2 run bay_pusher spidey_console      (run it in its OWN terminal: it reads the keyboard)

The key list (HELP below) stays at the top of the screen and the two status lines underneath are
redrawn in place, so holding a key never floods the terminal.

Publishes /cmd_vel (geometry_msgs/TwistStamped, 20 Hz) and /web_cage/command (std_msgs/String).
Shows /web_cage/state.  The key logic itself is in console_keys.py (unit-tested).
"""
import select
import shutil
import sys
import termios
import time
import tty

import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from bay_pusher.console_keys import DriveKeys

ARROWS = {'A': 'up', 'B': 'down', 'C': 'right', 'D': 'left'}   # terminal sends ESC [ A..D
HELP = """\
 WEBSLINGER CONSOLE
 DRIVE  (hold to move, let go to stop)
   W / up     forward    S / down   back
   A / left   turn left  D / right  turn right
   Q / E      curve forward-left / right
   space      stop now   + / -      gear
 WEB CAGE
   1  cage small sphere / cylinder
   2  cage large sphere
   R  release (gate up)    T  tuck (boom in)
 Ctrl+C  quit (stops the robot)"""
STATUS_ROW = HELP.count('\n') + 3          # screen row of the first status line (help + 1 blank line)


class SpideyConsole(Node):
    def __init__(self):
        super().__init__('spidey_console')
        self.declare_parameter('hold_timeout', 0.6)   # s: raise it if the robot stutters while a key is held
        self.keys = DriveKeys(hold_timeout=self.get_parameter('hold_timeout').value)
        self.lin = self.ang = 0.0
        self.cage_state = 'waiting for /web_cage/state ...'
        self.cmd_pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.cage_pub = self.create_publisher(String, '/web_cage/command', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/web_cage/state', self.on_state, latched)
        # Always publishing also feeds diff_drive_controller's 0.5 s safety timeout
        self.create_timer(0.05, self.publish_twist)

    @staticmethod
    def wall_time():
        """Key timing uses the PC clock: key repeats arrive in real time, even when Gazebo runs slower."""
        return time.monotonic()

    def on_state(self, msg):
        self.cage_state = msg.data
        self.show()

    def publish_twist(self):
        lin, ang = self.keys.twist(self.wall_time())
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_footprint'
        msg.twist.linear.x, msg.twist.angular.z = lin, ang
        self.cmd_pub.publish(msg)
        if (lin, ang) != (self.lin, self.ang):
            self.lin, self.ang = lin, ang
            self.show()

    def on_key(self, key):
        cage_cmd = self.keys.press(key, self.wall_time())
        if cage_cmd:
            self.cage_pub.publish(String(data=cage_cmd))
        self.show()

    def show(self):
        """Redraw the two status lines IN PLACE under the help text (nothing scrolls away)."""
        width = max(20, shutil.get_terminal_size((80, 24)).columns - 1)
        drive = f'  [{self.keys.gear_name}]  speed {self.lin:+.2f} m/s   turn {self.ang:+.2f} rad/s'
        cage = f'  cage: {self.cage_state}'
        # ESC 7 / ESC 8 = save / restore cursor; ESC[K = clear to end of line.  Lines are cut to the
        # terminal width so they can never wrap onto a new line.
        sys.stdout.write('\0337' + f'\033[{STATUS_ROW};1H\033[K' + drive[:width] +
                         f'\033[{STATUS_ROW + 1};1H\033[K' + cage[:width] + '\0338')
        sys.stdout.flush()


def read_key():
    """One key from stdin; arrow keys (ESC [ A..D) become 'up' / 'down' / 'left' / 'right'."""
    ch = sys.stdin.read(1)
    if ch != '\x1b':
        return ch
    if select.select([sys.stdin], [], [], 0.01)[0] and sys.stdin.read(1) == '[':
        if select.select([sys.stdin], [], [], 0.01)[0]:
            return ARROWS.get(sys.stdin.read(1), '')
    return ''        # a lone Esc does nothing


def main(args=None):
    if not sys.stdin.isatty():
        print('spidey_console needs a real terminal (run it with "ros2 run", not from a launch file).')
        return
    rclpy.init(args=args)
    node = SpideyConsole()
    sys.stdout.write('\033[2J\033[H' + HELP + '\n')     # clear the screen, help at the top
    saved = termios.tcgetattr(sys.stdin)
    try:
        tty.setcbreak(sys.stdin.fileno())          # single key presses, no Enter needed
        node.show()
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.01)
            while select.select([sys.stdin], [], [], 0)[0]:     # drain all waiting keys
                node.on_key(read_key())
    except KeyboardInterrupt:
        pass
    finally:
        node.keys.stop()
        node.publish_twist()                       # leave the robot stopped
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, saved)
        sys.stdout.write(f'\033[{STATUS_ROW + 3};1H')    # move below the status lines
        print('stopped.')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()