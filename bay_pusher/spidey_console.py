"""spidey_console.py - keyboard console: drive Webslinger and work the web cage from one terminal.

    ros2 run bay_pusher spidey_console      (run it in its OWN terminal: it reads the keyboard)

The key list (HELP below) stays at the top of the screen and the two status lines underneath are
redrawn in place, so holding a key never floods the terminal.

Publishes /cmd_vel (geometry_msgs/TwistStamped, 20 Hz - paused while the autopilot drives),
/web_cage/command and /autopilot/command (std_msgs/String).  Shows /web_cage/state and /autopilot/state.
The key logic itself is in console_keys.py (unit-tested).
"""
import random
import select
import shutil
import subprocess
import sys
import termios
import time
import tty

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from bay_pusher.console_keys import CARRY_TURN_LIMIT, DriveKeys

ARROWS = {'A': 'up', 'B': 'down', 'C': 'right', 'D': 'left'}   # terminal sends ESC [ A..D
# what each key does, for the "last key" display
KEY_NAMES = {'w': 'W forward', 'up': 'UP forward', 's': 'S back', 'down': 'DOWN back',
             'a': 'A turn left', 'left': 'LEFT turn left', 'd': 'D turn right', 'right': 'RIGHT turn right',
             'q': 'Q curve left', 'e': 'E curve right', ' ': 'SPACE stop', '+': '+ gear up', '=': '+ gear up',
             '-': '- gear down', '_': '- gear down', 'c': 'C cage small', 'b': 'B cage BIG', 'r': 'R release',
             't': 'T tuck', '1': '1 small sphere', '2': '2 big sphere', '3': '3 cylinder', '4': '4 all three',
             '5': '5 go to bay', '0': '0 go home', 'x': 'X shuffle', 'z': 'Z restart'}
HELP = """\
 WEBSLINGER CONSOLE
 DRIVE  (hold to move, let go to stop)
   W / up     forward    S / down   back
   A / left   turn left  D / right  turn right
   Q / E      curve forward-left / right
   space      stop now   + / -      gear
 WEB CAGE
   C  cage small sphere / cylinder
   B  cage BIG sphere (+ side web wings)
      (net goes out, drops, pulls it in)
   R  release (net up)     T  tuck (boom in)
 AUTOPILOT (find, cage, deliver to the bay)
   1 small sphere  2 big sphere  3 cylinder
   4 all three     5 go to bay   0 go home
   drive key / space = stop the autopilot
 TEST (the world's own object spawner)
   X  shuffle the objects (press 0 first)
   Z  restart: objects back, cage in, go home
 RVIZ CLICKS
   2D Goal Pose   drive there, face the arrow
   Publish Point  on an object: deliver it
 Ctrl+C  quit (stops the robot)"""
STATUS_ROW = HELP.count('\n') + 3          # screen row of the first status line (help + 1 blank line)


class SpideyConsole(Node):
    def __init__(self):
        super().__init__('spidey_console')
        self.declare_parameter('hold_timeout', 0.6)   # s: raise it if the robot stutters while a key is held
        self.keys = DriveKeys(hold_timeout=self.get_parameter('hold_timeout').value)
        self.lin = self.ang = 0.0              # what this console is commanding
        self.odom_lin = self.odom_ang = 0.0    # what the robot is actually doing (from /odom)
        self.last_key = '-'
        self.drive_key = '-'                   # the drive key being held (shown while it is)
        self.auto_job = ''                     # the autopilot job started from this console
        self.cage_state = 'waiting for /web_cage/state ...'
        self.auto_state = 'waiting for /autopilot/state ...'
        self.cargo = ''
        self.cmd_pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.cage_pub = self.create_publisher(String, '/web_cage/command', 10)
        self.auto_pub = self.create_publisher(String, '/autopilot/command', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/web_cage/state', self.on_state, latched)
        self.create_subscription(String, '/autopilot/state', self.on_auto_state, latched)
        self.create_subscription(String, '/webslinger/cargo', self.on_cargo, latched)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        # Always publishing also feeds diff_drive_controller's 0.5 s safety timeout
        self.create_timer(0.05, self.publish_twist)
        self.create_timer(0.25, self.show)      # keeps the robot's real speed on screen up to date

    @staticmethod
    def wall_time():
        """Key timing uses the PC clock: key repeats arrive in real time, even when Gazebo runs slower."""
        return time.monotonic()

    def on_state(self, msg):
        self.cage_state = msg.data
        if not msg.data.startswith('MOVING'):     # cage finished (or failed): stop the assist creep
            self.keys.end_creep()
        self.show()

    def on_odom(self, msg):
        self.odom_lin = msg.twist.twist.linear.x
        self.odom_ang = msg.twist.twist.angular.z

    def on_cargo(self, msg):
        self.cargo = msg.data
        self.show()

    def on_auto_state(self, msg):
        self.auto_state = msg.data
        if not msg.data.startswith('RUNNING'):
            self.auto_job = ''                     # finished / cancelled: the next job may be an RViz click
        if msg.data.startswith('TILT'):            # tilt guard tripped: stop driving too
            self.keys.stop()
        self.show()

    @property
    def autopilot_driving(self):
        return self.auto_state.startswith('RUNNING')

    def publish_twist(self):
        if self.autopilot_driving:                 # the autopilot owns /cmd_vel: stay quiet
            return
        # the big sphere can be flung out on fast turns: cap the turn rate while it is caged
        limit = CARRY_TURN_LIMIT if self.cage_state.startswith('CAGED_LARGE') else None
        lin, ang = self.keys.twist(self.wall_time(), limit)
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_footprint'
        msg.twist.linear.x, msg.twist.angular.z = lin, ang
        self.cmd_pub.publish(msg)
        if (lin, ang) != (self.lin, self.ang):
            self.lin, self.ang = lin, ang
            self.show()

    def on_key(self, key):
        k = key.lower() if len(key) == 1 else key
        self.last_key = KEY_NAMES.get(k, f'{key!r} (not used)')
        if self.keys.takes_control(key) and k != ' ':
            self.drive_key = self.last_key
        if self.autopilot_driving and self.keys.takes_control(key):
            self.auto_pub.publish(String(data='cancel'))
            self.auto_state = 'CANCELLED | driver took over'
        cmd = self.keys.press(key, self.wall_time())
        if cmd == 'tool:shuffle':
            self.shuffle()
        elif cmd == 'tool:restart':
            self.restart()
        elif cmd and cmd.startswith('auto:'):
            self.auto_job = self.last_key
            self.auto_pub.publish(String(data=cmd[5:]))
        elif cmd:
            self.cage_pub.publish(String(data=cmd))
        self.show()

    def respawn(self, layout, seed=None):
        """Run the world's spawner (assessment_bay spawn_objects.py): it removes the three objects and places them
        again.  Output goes to /tmp/spidey_spawn.log so the console screen stays clean."""
        args = ['ros2', 'run', 'assessment_bay', 'spawn_objects.py', '--ros-args', '-p', f'layout:={layout}']
        if seed is not None:
            args += ['-p', f'seed:={seed}']
        with open('/tmp/spidey_spawn.log', 'a') as log:
            subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)

    def restart(self):
        """Back to the start of a trial: objects at their fixed positions, the autopilot forgets everything,
        the cage tucks in and the robot drives home (driving, not teleporting - SLAM keeps its map)."""
        self.auto_pub.publish(String(data='forget'))
        self.cage_pub.publish(String(data='stow'))
        try:
            self.respawn('fixed')
            self.auto_pub.publish(String(data='go_home'))
            self.auto_state = 'RESTART | objects back at their start positions, driving home'
        except OSError as e:
            self.auto_state = f'RESTART FAILED | {e}'

    def shuffle(self):
        """Respawn the three objects at a random layout with the WORLD's own spawner (assessment_bay
        spawn_objects.py, layout:=random - it keeps them clear of walls, pillars, the bay and the start pad),
        and tell the autopilot to forget where they were.  A test tool, like moving the objects by hand: the
        robot still has to find them with its camera."""
        seed = random.randrange(100000)
        self.auto_pub.publish(String(data='forget'))
        try:
            self.respawn('random', seed)
            self.auto_state = f'SHUFFLED | random layout, seed {seed} (repeat it: layout:=random seed:={seed})'
        except OSError as e:
            self.auto_state = f'SHUFFLE FAILED | {e}'

    def active(self):
        """What is in control right now: the held drive key, the cage creep, the autopilot job, or nothing."""
        if self.keys.creeping:
            return 'creep (caging)'
        if self.keys.holding(self.wall_time()):
            return self.drive_key + ' (held)'
        if self.autopilot_driving:
            return 'auto ' + (self.auto_job or '(RViz click)')
        return 'stopped'

    def show(self):
        """Redraw the two status lines IN PLACE under the help text (nothing scrolls away)."""
        width = max(20, shutil.get_terminal_size((80, 24)).columns - 1)
        gear = 'CREEP' if self.keys.creeping else self.keys.gear_name
        drive = (f'  [{gear}]  ACTIVE: {self.active():<22} robot {self.odom_lin:+.2f} m/s  '
                 f'turn {self.odom_ang:+.2f} rad/s   last key: {self.last_key}')
        cargo = f'  [cargo {self.cargo}]' if self.cargo and not self.cargo.startswith('EMPTY') else ''
        cage = f'  cage: {self.cage_state}{cargo}'
        auto = f'  auto: {self.auto_state}'
        # ESC 7 / ESC 8 = save / restore cursor; ESC[K = clear to end of line.  Lines are cut to the
        # terminal width so they can never wrap onto a new line.
        sys.stdout.write('\0337' + f'\033[{STATUS_ROW};1H\033[K' + drive[:width] +
                         f'\033[{STATUS_ROW + 1};1H\033[K' + cage[:width] +
                         f'\033[{STATUS_ROW + 2};1H\033[K' + auto[:width] + '\0338')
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
        sys.stdout.write(f'\033[{STATUS_ROW + 4};1H')    # move below the status lines
        print('stopped.')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
