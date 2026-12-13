"""cage_sequencer.py - moves the web cage one safe step at a time (pure Python, no ROS).

Why a sequencer?  ``cage_controller`` (ros2_control) moves all three joints at once.  Sent straight from
stowed to "caged", the gate would drop WHILE the boom slides out, landing on top of the object.  So
every action is a list of steps, and each step only starts when the previous one has been reached:

    cage_small / cage_large : gate UP  ->  boom OUT (gate up)  ->  gate DOWN in front of the object
    release                 : gate UP  (boom stays out, so the robot can simply reverse away)
    stow                    : gate UP  ->  boom IN          (back inside the 0.5 m footprint)

Safety checks while a step runs:
  * STALL: no joint moves for ``stall_time`` s before the target is reached.
      - gate going DOWN stalls  -> something is under the gate (object not seated in the V):
        the gate goes straight back UP and the state becomes BLOCKED.
      - anything else stalls    -> hold where it is and report STUCK.
  * TIMEOUT: a step takes longer than ``timeout`` s -> hold and report STUCK.

The ROS node (web_cage_node.py) feeds joint positions in with ``update()`` and publishes whatever
target it returns.
"""
from bay_pusher import cage_geometry as geo

ACTIONS = ('cage_small', 'cage_large', 'release', 'stow')

# names used in /web_cage/state
STOWED, OPEN, CAGED_SMALL, CAGED_LARGE = 'STOWED', 'OPEN', 'CAGED_SMALL', 'CAGED_LARGE'
MOVING, BLOCKED, STUCK, UNKNOWN = 'MOVING', 'BLOCKED', 'STUCK', 'UNKNOWN'


class CageSequencer:
    """Turns an action into ordered joint targets and watches them being reached."""

    def __init__(self, tolerance=0.01, stall_time=0.8, timeout=10.0, stall_motion=0.002):
        self.tolerance = tolerance          # m: a joint is "there" when closer than this
        self.stall_time = stall_time        # s without motion before we call it a stall
        self.timeout = timeout              # s allowed for one step
        self.stall_motion = stall_motion    # m: smaller moves than this count as "not moving"

        self.state = UNKNOWN
        self.message = 'waiting for joint states'
        self.target = None                  # last (b1, b2, gate) target handed out
        self._steps = []                    # remaining [(target, label), ...]
        self._final = None                  # state name when all steps are done
        self._step_start = None
        self._last_motion = None
        self._ref = None                    # joint positions when motion was last seen

    # ------------------------------------------------------------------ requests
    def request(self, action, pos, now):
        """Start ``action`` from joint positions ``pos`` (tuple b1, b2, gate). Returns (ok, message)."""
        if action not in ACTIONS:
            return False, f'unknown action "{action}" (use one of {", ".join(ACTIONS)})'
        if pos is None:
            return False, 'no joint states yet - is the simulation running?'
        b1, b2, gate = pos
        up_here = (b1, b2, 0.0)             # gate up, boom where it is now

        if action in ('cage_small', 'cage_large'):
            kind = action.split('_')[1]
            steps = [(up_here, 'raising gate'),
                     (geo.open_joints(kind), 'extending boom'),
                     (geo.cage_joints(kind), 'dropping gate')]
            final = CAGED_SMALL if kind == 'small' else CAGED_LARGE
        elif action == 'release':
            steps, final = [(up_here, 'raising gate')], OPEN
        else:   # stow
            steps, final = [(up_here, 'raising gate'), (geo.STOWED, 'retracting boom')], STOWED

        self._steps, self._final = steps, final
        self._start_next_step(pos, now)
        return True, f'{action}: started'

    # ------------------------------------------------------------------ periodic update
    def update(self, pos, now):
        """Feed the latest joint positions. Returns the target to command (b1, b2, gate) or None."""
        if pos is None:
            return None
        if self.state == UNKNOWN:           # first joint states: just report where we are
            self.state = STOWED if all(abs(v) < self.tolerance for v in pos) else OPEN
            self.message = 'ready'
            return None
        if self.state != MOVING:
            return self.target

        target, label = self._steps[0]
        if self._reached(pos, target):
            self._steps.pop(0)
            if self._steps:
                self._start_next_step(pos, now)
            else:
                self.state, self.message = self._final, 'done'
            return self.target

        # progress / stall bookkeeping
        if max(abs(p - r) for p, r in zip(pos, self._ref)) > self.stall_motion:
            self._ref, self._last_motion = pos, now
        stalled = now - self._last_motion > self.stall_time
        timed_out = now - self._step_start > self.timeout

        if stalled and self._reached(pos, target, slack=3.0):
            # creeping in the last few mm (or resting on the bay floor): close enough - step done
            self._step_start = now
            self._steps[0] = (tuple(pos), label)
            return self.update(pos, now)

        if stalled and label == 'dropping gate':
            # Something is under the gate: never press down on an object - lift straight back up.
            self.target = (pos[0], pos[1], 0.0)
            self._steps = []
            self.state = BLOCKED
            self.message = 'gate blocked: push the object fully into the V, then try again'
        elif stalled or timed_out:
            self.target = tuple(pos)        # hold still where we are
            self._steps = []
            self.state = STUCK
            self.message = f'{label} {"stalled" if stalled else "timed out"} - holding position'
        return self.target

    # ------------------------------------------------------------------ helpers
    def _start_next_step(self, pos, now):
        self.target, label = self._steps[0]
        self.state, self.message = MOVING, label
        self._step_start = self._last_motion = now
        self._ref = tuple(pos)

    def _reached(self, pos, target, slack=1.0):
        return all(abs(p - t) < self.tolerance * slack for p, t in zip(pos, target))
