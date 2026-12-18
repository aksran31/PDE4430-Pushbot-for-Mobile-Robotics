"""cage_sequencer.py - moves the web cage one safe step at a time (pure Python, no ROS).

Why a sequencer?  ``cage_controller`` (ros2_control) moves all three joints at once.  Sent straight from
stowed to "caged", the net would drop WHILE the boom slides out, landing on top of the object.  So
every action is a list of steps, and each step only starts when the previous one has been reached:

    cage_small / cage_large : net UP  ->  boom OUT past the object  ->  net DOWN (clear floor)
                              ->  boom pulled IN: the net closes snugly round the object
    release                 : net UP  (boom stays out, so the robot can simply reverse away)
    stow                    : net UP  ->  boom IN          (back inside the 0.5 m footprint)

Safety checks while a step runs:
  * STALL: no joint moves for ``stall_time`` s before the target is reached.
      - net going DOWN stalls   -> something is under the net: it goes straight back UP -> BLOCKED.
      - boom PULLING IN stalls  -> the net is pressing the object into the V: that is the goal -> CAGED.
      - boom going OUT stalls   -> something (a wall) is in the way: if it is already past the cage pose,
                                   drop the net there; otherwise hold -> STUCK.
      - anything else stalls    -> hold where it is and report STUCK.
  * TIMEOUT: a step takes longer than ``timeout`` s -> hold and report STUCK.

The ROS node (web_cage_node.py) feeds joint positions in with ``update()`` and publishes whatever
target it returns.
"""
from bay_pusher import cage_geometry as geo

ACTIONS = ('cage_small', 'cage_large', 'release', 'stow')

# names used in /web_cage/state
STOWED, OPEN, CAGED_SMALL, CAGED_LARGE = 'STOWED', 'OPEN', 'CAGED_SMALL', 'CAGED_LARGE'
LOOSEN = 0.04            # each boom stage moves out this much before the net lifts (net 8 cm off the object)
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
        self.target = None                  # last (boom_1, boom_2, gate) target handed out
        self._steps = []                    # remaining [(target, label), ...]
        self._final = None                  # state name when all steps are done
        self._step_start = None
        self._last_motion = None
        self._ref = None                    # joint positions when motion was last seen
        self._cage_reach = 0.0

    # ------------------------------------------------------------------ requests
    def request(self, action, pos, now):
        """Start ``action`` from joint positions ``pos`` (boom_1, boom_2, gate). Returns (ok, message)."""
        if action not in ACTIONS:
            return False, f'unknown action "{action}" (use one of {", ".join(ACTIONS)})'
        if pos is None:
            return False, 'no joint states yet - is the simulation running?'
        b1, b2, _gate = pos
        up_here = (b1, b2, 0.0)             # net up, boom where it is now

        if action in ('cage_small', 'cage_large'):
            kind = action.split('_')[1]
            b1c, b2c, drop = geo.cage_joints(kind)
            self._cage_reach = b1c + b2c
            steps = [(up_here, 'raising net'),
                     (geo.pull_out_joints(kind), 'extending boom'),
                     (lambda p, d=drop: (p[0], p[1], d), 'dropping net'),    # drop wherever the boom got to
                     ((b1c, b2c, drop), 'pulling in')]
            final = CAGED_SMALL if kind == 'small' else CAGED_LARGE
        elif action == 'release':
            if _gate > 0.1:
                # net down round an object: first move it a few cm AWAY from the object, so the pull-in squeeze
                # is let off, THEN lift it.  (Lifting it while squeezed flicked the big sphere away - video, v8.)
                loose = (min(b1 + LOOSEN, geo.BOOM_STROKE), min(b2 + LOOSEN, geo.BOOM_STROKE), _gate)
                steps = [(loose, 'loosening the net'), (lambda p: (p[0], p[1], 0.0), 'raising net')]
            else:
                steps = [(up_here, 'raising net')]
            final = OPEN
        else:   # stow
            steps, final = [(up_here, 'raising net'), (geo.STOWED, 'retracting boom')], STOWED

        self._steps, self._final = steps, final
        self._start_next_step(pos, now)
        return True, f'{action}: started'

    # ------------------------------------------------------------------ periodic update
    def update(self, pos, now):
        """Feed the latest joint positions. Returns the target to command (boom_1, boom_2, gate) or None."""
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

        if stalled and label == 'pulling in':
            # the net is pressing the object into the V - exactly what we want
            self.target = tuple(pos)
            self._steps = []
            self.state, self.message = self._final, 'done (net snug against the object)'
            return self.target

        if stalled and label == 'extending boom' and pos[0] + pos[1] >= self._cage_reach + 0.03:
            # a wall stops the boom, but it is already past the cage pose: drop the net here
            self._steps[0] = (tuple(pos), label)
            return self.update(pos, now)

        if stalled and label == 'loosening the net':
            # something in front (the bay's back wall): far enough - lift the net from here
            self._steps[0] = (tuple(pos), label)
            return self.update(pos, now)

        if stalled and label == 'dropping net':
            # Something is under the gate: never press down on an object - lift straight back up.
            self.target = (pos[0], pos[1], 0.0)
            self._steps = []
            self.state = BLOCKED
            self.message = 'net blocked: push the object fully into the V, then try again'
        elif stalled or timed_out:
            self.target = tuple(pos)        # hold still where we are
            self._steps = []
            self.state = STUCK
            self.message = f'{label} {"stalled" if stalled else "timed out"} - holding position'
        return self.target

    # ------------------------------------------------------------------ helpers
    def _start_next_step(self, pos, now):
        target, label = self._steps[0]
        if callable(target):                # a target that depends on where the joints are now
            target = target(pos)
            self._steps[0] = (target, label)
        self.target = target
        self.state, self.message = MOVING, label
        self._step_start = self._last_motion = now
        self._ref = tuple(pos)

    def _reached(self, pos, target, slack=1.0):
        return all(abs(p - t) < self.tolerance * slack for p, t in zip(pos, target))


class WebCage:
    """The cage sequencer plus the two side web wings (used for the big sphere only).

    cage_large   cage as usual, THEN swing the wing tips open and close the wings (tips first) round the sphere;
                 "CAGED_LARGE" is only reported once they are closed, so nothing drives off before the sphere
                 is ringed at the sides too
    release      wings open part-way first (clear of the sphere, still inside the bay walls), then the net lifts
    stow         wings fold back along the sides, the tips fold flat, then the boom tucks in
    cage_small   wings opened first if they were closed (the small objects don't need them)
    A wing that is blocked (a wall in the way) gives up after ``wing_timeout`` and the next step goes on anyway:
    the wings help hold the sphere, the net is what cages it.
    """

    BALL_BLOCK = 0.35          # rad (~20 deg): stopped this close to its target = the sphere, not a wall

    def __init__(self, seq=None, wing_tol=0.05, wing_timeout=3.5):
        self.seq = seq or CageSequencer()
        self.wing_tol, self.wing_timeout = wing_tol, wing_timeout
        self.wings = 'stowed'                      # where the wings are (or were last sent)
        self.wing_target = geo.wing_joints('stowed')
        self.wing_note = ''
        self._wing_move = None                     # (pose, start time) while the wings are moving
        self._wing_queue = []                      # poses still to go to after this one
        self._pending = None                       # sequencer action to start once the wings are there
        self._close_after = False                  # close the wings when the big sphere is caged

    def request(self, action, pos, wing_pos, now):
        if action in ACTIONS and wing_pos is None:
            return False, 'no wing joint states yet - is the simulation running?'
        if action not in ACTIONS or pos is None:
            return self.seq.request(action, pos, now)        # gives the proper error message
        self._close_after = action == 'cage_large'
        first = None
        if action == 'stow' and self.wings != 'stowed':
            first = ['ready', 'stowed']            # wings back with the tips still open, then the tips fold
        elif action in ('release', 'cage_small') and self.wings == 'closed':
            first = ['release']
        if first:
            self._move_wings(first, now)
            self._pending = action
            return True, f'{action}: moving the side wings first'
        self._pending = None
        return self.seq.request(action, pos, now)

    def _move_wings(self, poses, now):
        """Go through the wing poses in order (each one is reached, or given up on, before the next)."""
        pose, self._wing_queue = poses[0], list(poses[1:])
        self.wings, self.wing_target, self.wing_note = pose, geo.wing_joints(pose), ''
        self._wing_move = (pose, now)

    def update(self, pos, wing_pos, now):
        """Returns (cage target or None, wing target)."""
        if self._wing_move is not None and wing_pos is not None:
            pose, t0 = self._wing_move
            reached = all(abs(a - b) < self.wing_tol for a, b in zip(wing_pos, self.wing_target))
            if (reached or now - t0 > self.wing_timeout) and self._wing_queue:
                note = '' if reached else ' (a side wing was blocked)'
                self._move_wings(self._wing_queue, now)
                self.wing_note = note
            elif reached or now - t0 > self.wing_timeout:
                self._wing_move = None
                self.wing_note = (self.wing_note or '') if reached else ' (a side wing was blocked)'
                if not reached:
                    # v11r: a wing stopped NEAR its target is pressing on the caged sphere (it sat a little
                    # off-centre): keep pushing, which centres it - holding there (v11q) left a gap in the
                    # ring.  A wing stopped FAR from its target is on a wall or pillar: hold where it got to,
                    # so it can't lean on the robot hard enough to tip it.
                    self.wing_target = tuple(
                        t if abs(p - t) < self.BALL_BLOCK else p
                        for p, t in zip(wing_pos, self.wing_target))
                if self._pending:
                    self.seq.request(self._pending, pos, now)
                    self._pending = None
        cage_target = self.seq.update(pos, now)
        if self._close_after and self.seq.state == CAGED_LARGE and self._wing_move is None:
            self._close_after = False
            self._move_wings(['ready', 'closed'], now)
        return cage_target, self.wing_target

    @property
    def state(self):
        """What /web_cage/state shows."""
        if self._wing_move is not None or self._pending:
            verb = {'closed': 'closing', 'release': 'opening', 'stowed': 'folding', 'ready':
                    'folding' if self._wing_queue == ['stowed'] else 'opening the tips of'}[self.wings]
            return f'{MOVING} | {verb} the side wings'
        text = f'{self.seq.state} | {self.seq.message}'
        if self.seq.state == CAGED_LARGE and self.wings == 'closed':
            text += ', side wings closed' + self.wing_note
        return text
