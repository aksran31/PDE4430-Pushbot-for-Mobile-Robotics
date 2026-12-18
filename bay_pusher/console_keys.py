"""console_keys.py - keyboard -> drive / cage logic for spidey_console (pure Python, unit-tested).

Game-style driving: HOLD a key to move, let go to stop.
A terminal only reports key *presses*.  While a key is held, the keyboard's auto-repeat keeps sending it
(first repeat after ~0.5 s, then ~30 per second).  So the robot keeps moving while presses keep arriving,
and stops ``hold_timeout`` seconds after the last one.  A single tap is therefore a short NUDGE, which is
handy for the small corrections the brief marks.

    W / S  or  up / down        forward / back            (hold)
    A / D  or  left / right     turn on the spot          (hold)
    Q / E                       curve forward-left / right (hold)
    space                       stop now
    + / -                       speed gear up / down (slow, normal, fast)
    C / B                       CAGE the small sphere or cylinder / the BIG sphere.  The robot stops; the
                                net goes out PAST the object, drops, and is pulled in round it.
    R                           release (gate up)
    T                           tuck (gate up, boom in)
    1 / 2 / 3                   AUTOPILOT: small sphere / large sphere / cylinder - find it with the
                                camera, cage it, carry it into the bay, release it, back out.
    4                           AUTOPILOT: all three, one after the other.
    5 / 0                       AUTOPILOT: drive to the bay entrance / back home to the start pad.
                                Any drive key or space takes back control.
"""

# (linear m/s, angular rad/s) per gear - slow is for lining up and seating objects in the V
GEARS = ((0.15, 0.50), (0.30, 0.80), (0.50, 1.20))   # fast = the controller's 0.5 m/s limit
CARRY_TURN_LIMIT = 0.45                 # rad/s while the big sphere is caged: faster turns can fling it out
GEAR_NAMES = ('slow', 'normal', 'fast')

# key -> (forward sign, turn sign).  Arrow keys arrive as escape sequences and are mapped by the console.
DRIVE_KEYS = {
    'w': (1, 0), 'up': (1, 0),
    's': (-1, 0), 'down': (-1, 0),
    'a': (0, 1), 'left': (0, 1),
    'd': (0, -1), 'right': (0, -1),
    'q': (1, 1), 'e': (1, -1),          # forward while turning: a gentle curve
}
CAGE_KEYS = {'c': 'cage_small', 'b': 'cage_large', 'r': 'release', 't': 'stow'}
CREEP_KEYS = ()                         # (v4 crept forward while caging; the v5 pull-in cage needs no creep)
AUTO_KEYS = {'1': 'deliver_small', '2': 'deliver_large', '3': 'deliver_cylinder', '4': 'deliver_all',
             '5': 'go_bay', '0': 'go_home'}
TOOL_KEYS = {'x': 'shuffle', 'z': 'restart'}   # test tools: objects at random / back to the start, robot home
REVERSE_SCALE = 0.7                     # reverse a little slower than forward
CREEP_SPEED = 0.04                      # m/s while the cage closes (keys C / B)
CREEP_MAX_TIME = 8.0                    # s: never creep longer than this, whatever happens
CURVE_TURN_SCALE = 0.6                  # Q/E turn gentler than A/D


class DriveKeys:
    """Holds the drive state.  ``press(key, now)`` on every key, ``twist(now)`` at 10 Hz."""

    def __init__(self, hold_timeout=0.6, gear=1):
        self.hold_timeout = hold_timeout     # s after the last press before stopping
        self.gear = gear
        self._motion = (0, 0)                # (forward sign, turn sign) of the held key
        self._last_press = None
        self._creep_since = None             # time the cage-assist creep started, or None

    def press(self, key, now):
        """Handle one key.  Returns None, a cage command ('cage_small' / 'cage_large' / 'release' / 'stow'),
        an autopilot command prefixed 'auto:' ('auto:deliver_large' ...) or a tool prefixed 'tool:'."""
        key = key.lower() if len(key) == 1 else key
        if key in DRIVE_KEYS:
            self._creep_since = None         # any drive key takes over from the creep
            self._motion, self._last_press = DRIVE_KEYS[key], now
        elif key == ' ':
            self.stop()
        elif key in ('+', '='):
            self.gear = min(self.gear + 1, len(GEARS) - 1)
        elif key in ('-', '_'):
            self.gear = max(self.gear - 1, 0)
        elif key in CAGE_KEYS:
            self.stop()
            if key in CREEP_KEYS:            # closing the cage: creep so the object stays in the V
                self._creep_since = now
            return CAGE_KEYS[key]
        elif key in AUTO_KEYS:
            self.stop()                      # the autopilot drives from now on
            return 'auto:' + AUTO_KEYS[key]
        elif key in TOOL_KEYS:
            self.stop()
            return 'tool:' + TOOL_KEYS[key]
        return None

    @staticmethod
    def takes_control(key):
        """True for keys that mean "I am driving now" (they cancel a running autopilot)."""
        key = key.lower() if len(key) == 1 else key
        return key in DRIVE_KEYS or key == ' '

    def stop(self):
        self._motion, self._last_press, self._creep_since = (0, 0), None, None

    def end_creep(self):
        """Called when the cage reports it has finished (CAGED / BLOCKED / STUCK ...)."""
        self._creep_since = None

    def holding(self, now):
        """True while a drive key is being held (pressed again within hold_timeout)."""
        return self._motion != (0, 0) and self._last_press is not None and \
            now - self._last_press <= self.hold_timeout

    @property
    def creeping(self):
        return self._creep_since is not None

    def twist(self, now, turn_limit=None):
        """(linear, angular) to send now: creep, the held key's motion, or zero once the key is released.
        ``turn_limit`` caps the turn rate (the console passes CARRY_TURN_LIMIT while the big sphere is caged)."""
        if self._creep_since is not None:
            if now - self._creep_since < CREEP_MAX_TIME:
                return CREEP_SPEED, 0.0
            self._creep_since = None
        if self._last_press is None or now - self._last_press > self.hold_timeout:
            self._motion = (0, 0)
            return 0.0, 0.0
        fwd, turn = self._motion
        lin_max, ang_max = GEARS[self.gear]
        lin = fwd * lin_max * (REVERSE_SCALE if fwd < 0 else 1.0)
        ang = turn * ang_max * (CURVE_TURN_SCALE if fwd else 1.0)
        if turn_limit is not None:
            ang = max(-turn_limit, min(turn_limit, ang))
        return lin, ang

    @property
    def gear_name(self):
        return GEAR_NAMES[self.gear]
