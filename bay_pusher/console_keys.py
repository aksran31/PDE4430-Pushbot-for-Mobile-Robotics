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
    1 / 2                       cage small sphere or cylinder / cage large sphere
    R                           release (gate up)
    T                           tuck (gate up, boom in)
"""

# (linear m/s, angular rad/s) per gear - slow is for lining up and seating objects in the V
GEARS = ((0.08, 0.35), (0.15, 0.6), (0.25, 0.9))
GEAR_NAMES = ('slow', 'normal', 'fast')

# key -> (forward sign, turn sign).  Arrow keys arrive as escape sequences and are mapped by the console.
DRIVE_KEYS = {
    'w': (1, 0), 'up': (1, 0),
    's': (-1, 0), 'down': (-1, 0),
    'a': (0, 1), 'left': (0, 1),
    'd': (0, -1), 'right': (0, -1),
    'q': (1, 1), 'e': (1, -1),          # forward while turning: a gentle curve
}
CAGE_KEYS = {'1': 'cage_small', '2': 'cage_large', 'r': 'release', 't': 'stow'}
REVERSE_SCALE = 0.7                     # reverse a little slower than forward
CURVE_TURN_SCALE = 0.6                  # Q/E turn gentler than A/D


class DriveKeys:
    """Holds the drive state.  ``press(key, now)`` on every key, ``twist(now)`` at 10 Hz."""

    def __init__(self, hold_timeout=0.6, gear=1):
        self.hold_timeout = hold_timeout     # s after the last press before stopping
        self.gear = gear
        self._motion = (0, 0)                # (forward sign, turn sign) of the held key
        self._last_press = None

    def press(self, key, now):
        """Handle one key. Returns a cage command string, or None."""
        key = key.lower() if len(key) == 1 else key
        if key in DRIVE_KEYS:
            self._motion, self._last_press = DRIVE_KEYS[key], now
        elif key == ' ':
            self.stop()
        elif key in ('+', '='):
            self.gear = min(self.gear + 1, len(GEARS) - 1)
        elif key in ('-', '_'):
            self.gear = max(self.gear - 1, 0)
        elif key in CAGE_KEYS:
            self.stop()                      # never drive and move the cage on the same key press
            return CAGE_KEYS[key]
        return None

    def stop(self):
        self._motion, self._last_press = (0, 0), None

    def twist(self, now):
        """(linear, angular) to send now: the held key's motion, or zero once the key is released."""
        if self._last_press is None or now - self._last_press > self.hold_timeout:
            self._motion = (0, 0)
            return 0.0, 0.0
        fwd, turn = self._motion
        lin_max, ang_max = GEARS[self.gear]
        lin = fwd * lin_max * (REVERSE_SCALE if fwd < 0 else 1.0)
        ang = turn * ang_max * (CURVE_TURN_SCALE if fwd else 1.0)
        return lin, ang

    @property
    def gear_name(self):
        return GEAR_NAMES[self.gear]
