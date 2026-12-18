"""Unit tests for the web cage and console logic (no ROS or Gazebo needed).

    cd ~/ros2_ws/src/PDE4430-Pushbot-for-Mobile-Robotics
    python3 -m pytest test/ -v
"""
import math
import pytest

from bay_pusher import cage_geometry as geo
from bay_pusher.cage_sequencer import (BLOCKED, CAGED_LARGE, CAGED_SMALL, MOVING, OPEN, STOWED, STUCK,
                                       CageSequencer, WebCage)
from bay_pusher.console_keys import DriveKeys


# ------------------------------------------------------------------ geometry
def test_objects_seat_on_the_centre_line():
    assert geo.seat_x(0.10) == pytest.approx(0.247, abs=0.002)
    assert geo.seat_x(0.30) == pytest.approx(0.465, abs=0.002)


def test_cage_poses_match_the_urdf_check_and_joint_limits():
    # same numbers tools/check_footprint.py measures on the URDF
    b1, b2, g = geo.cage_joints('large')
    assert b1 == b2 and b1 + b2 == pytest.approx(0.593, abs=0.003) and g == pytest.approx(0.42)
    b1, b2, g = geo.cage_joints('small')
    assert b1 + b2 == pytest.approx(0.175, abs=0.003) and g == pytest.approx(0.56)
    for kind in geo.OBJECTS:
        b1, b2, g = geo.cage_joints(kind)
        assert 0 <= b1 <= geo.BOOM_STROKE and 0 <= g <= geo.GATE_DROP_MAX


def test_net_is_close_round_each_object_but_never_touches_it():
    for kind in geo.OBJECTS:
        assert 0.005 < geo.net_gap_to_object(kind) < 0.03


def test_small_net_spans_the_small_sphere_equator_and_the_cylinder_centre_of_mass():
    lo = geo.OBJECTS['small'].hold_z - geo.GATE_H / 2
    hi = geo.OBJECTS['small'].hold_z + geo.GATE_H / 2
    assert lo < 0.10 < hi and lo < 0.20 < hi and lo > 0.03     # and it does not scrape the floor


def test_raised_net_clears_the_large_sphere():
    assert geo.GATE_UP_Z - geo.GATE_H / 2 > 0.60 + 0.03


# ------------------------------------------------------------------ sequencer, with a fake cage
class FakeCage:
    """Joints move towards the target at ``speed`` m/s, except the net stops at ``gate_floor``."""

    def __init__(self, speed=0.3, gate_floor=None, boom_stuck=False, boom_min=None, boom_max=None):
        self.pos = [0.0, 0.0, 0.0]
        self.speed, self.gate_floor, self.boom_stuck = speed, gate_floor, boom_stuck
        self.boom_min, self.boom_max = boom_min, boom_max     # an object / a wall stops the boom here

    def step(self, target, dt):
        if target is None:
            return
        for i, t in enumerate(target):
            if i < 2 and self.boom_stuck:
                continue
            self.pos[i] += max(-self.speed * dt, min(self.speed * dt, t - self.pos[i]))
        if self.gate_floor is not None:
            self.pos[2] = min(self.pos[2], self.gate_floor)
        for i in (0, 1):
            if self.boom_max is not None:
                self.pos[i] = min(self.pos[i], self.boom_max)
            if self.boom_min is not None and self.pos[2] > 0.3:    # net down: the object stops the pull-in
                self.pos[i] = max(self.pos[i], self.boom_min)


def run(seq, cage, action, seconds=12.0, dt=0.05):
    """Request ``action`` and simulate; returns the list of distinct targets in order."""
    t = 0.0
    seq.update(tuple(cage.pos), t)                     # first joint states
    ok, _ = seq.request(action, tuple(cage.pos), t)
    assert ok
    targets = []
    while t < seconds:
        target = seq.update(tuple(cage.pos), t)
        if target is not None and (not targets or targets[-1] != target):
            targets.append(target)
        cage.step(target, dt)
        t += dt
    return targets


@pytest.mark.parametrize('action, kind, final', [('cage_large', 'large', CAGED_LARGE),
                                                 ('cage_small', 'small', CAGED_SMALL)])
def test_cage_extends_past_drops_then_pulls_in(action, kind, final):
    seq, cage = CageSequencer(), FakeCage()
    targets = run(seq, cage, action)
    assert seq.state == final
    out, drop, pull = targets[-3:]                              # (net already up at the start)
    assert out[2] == 0.0                                        # net stays up while the boom goes out
    assert out[0] > geo.cage_joints(kind)[0]                    # ...out PAST the cage pose
    assert drop[:2] == pytest.approx(out[:2], abs=0.011) and drop[2] > 0.3   # dropped out there
    assert pull == geo.cage_joints(kind)                        # then pulled in to the cage pose
    assert tuple(cage.pos) == pytest.approx(geo.cage_joints(kind), abs=0.01)


def test_pull_in_stopped_by_the_object_counts_as_caged():
    kind = 'large'
    b_snug = geo.cage_joints(kind)[0] + 0.03                    # the object stops the net 6 cm early
    seq, cage = CageSequencer(), FakeCage(boom_min=b_snug)
    run(seq, cage, 'cage_large')
    assert seq.state == CAGED_LARGE and 'snug' in seq.message


def test_wall_stops_the_boom_but_past_the_cage_pose_still_cages():
    b_wall = geo.cage_joints('small')[0] + 0.03                 # a wall 6 cm beyond the cage pose
    seq, cage = CageSequencer(), FakeCage(boom_max=b_wall)
    run(seq, cage, 'cage_small')
    assert seq.state == CAGED_SMALL


def test_wall_before_the_cage_pose_is_reported():
    seq, cage = CageSequencer(), FakeCage(boom_max=geo.cage_joints('large')[0] - 0.05)
    run(seq, cage, 'cage_large')
    assert seq.state == STUCK


def test_release_first_loosens_the_net_then_lifts_it():
    # lifting a net that is squeezing the big sphere into the V flicked it away (video): ease it off first
    from bay_pusher.cage_sequencer import LOOSEN
    seq, cage = CageSequencer(), FakeCage()
    run(seq, cage, 'cage_large')
    boom_before, drop = list(cage.pos[:2]), cage.pos[2]
    targets = run(seq, cage, 'release')
    assert seq.state == OPEN and cage.pos[2] == pytest.approx(0.0, abs=0.01)
    first = targets[0]
    assert first[2] == pytest.approx(drop) and first[0] == pytest.approx(boom_before[0] + LOOSEN)   # net still down
    assert cage.pos[0] == pytest.approx(boom_before[0] + LOOSEN, abs=0.01)                          # then lifted


def test_release_with_a_wall_in_front_still_lifts_the_net():
    seq, cage = CageSequencer(), FakeCage()
    run(seq, cage, 'cage_large')
    cage.boom_max = cage.pos[0]                       # the bay's back wall: the boom can't move out at all
    run(seq, cage, 'release')
    assert seq.state == OPEN and cage.pos[2] == pytest.approx(0.0, abs=0.01)


def test_release_when_the_net_is_already_up_does_not_move_the_boom():
    seq, cage = CageSequencer(), FakeCage()
    run(seq, cage, 'stow')
    run(seq, cage, 'release')
    assert seq.state == OPEN and cage.pos == [0.0, 0.0, 0.0]


def test_stow_returns_to_the_spawn_pose():
    seq, cage = CageSequencer(), FakeCage()
    run(seq, cage, 'cage_large')
    run(seq, cage, 'stow')
    assert seq.state == STOWED and max(abs(v) for v in cage.pos) < 0.011


def test_net_landing_on_an_object_lifts_back_up():
    seq, cage = CageSequencer(), FakeCage(gate_floor=0.2)
    targets = run(seq, cage, 'cage_large')
    assert seq.state == BLOCKED
    assert targets[-1][2] == 0.0
    assert cage.pos[2] == pytest.approx(0.0, abs=0.01)


def test_net_stopping_just_short_counts_as_caged():
    seq, cage = CageSequencer(), FakeCage(gate_floor=geo.cage_joints('large')[2] - 0.02)
    run(seq, cage, 'cage_large')
    assert seq.state == CAGED_LARGE


def test_net_is_dropped_clear_of_the_object():
    for kind in ('small', 'large'):
        obj = geo.OBJECTS[kind]
        front = geo.seat_x(obj.radius) + obj.radius
        net_out = geo.GATE_STOWED_X + 2 * geo.pull_out_joints(kind)[0]
        assert net_out - geo.NET_SWEEP - front > 0.05 or net_out - front > 0.12


def test_boom_that_cannot_move_is_reported_and_held():
    seq, cage = CageSequencer(), FakeCage(boom_stuck=True)
    targets = run(seq, cage, 'cage_large')
    assert seq.state == STUCK
    assert targets[-1] == pytest.approx(tuple(cage.pos))


def test_bad_requests_are_refused():
    seq = CageSequencer()
    assert seq.request('cage_small', None, 0.0)[0] is False
    assert seq.request('fly', (0, 0, 0), 0.0)[0] is False
    assert seq.state != MOVING


# ------------------------------------------------------------------ console keys
def test_holding_w_drives_forward_and_releasing_stops():
    k = DriveKeys(hold_timeout=0.6)
    assert k.press('w', 0.0) is None
    assert k.twist(0.1)[0] > 0
    for t in (0.5, 0.53, 0.56, 0.6):              # auto-repeat while the key is held
        k.press('w', t)
    assert k.twist(1.1)[0] > 0                     # still held (last repeat 0.5 s ago)
    assert k.twist(1.3) == (0.0, 0.0)              # released: stops by itself


def test_wasd_directions_and_arrows():
    k = DriveKeys()
    k.press('s', 0)
    assert k.twist(0)[0] < 0
    k.press('a', 0)
    assert k.twist(0)[1] > 0 and k.twist(0)[0] == 0
    k.press('D', 0)                                # caps lock does not matter
    assert k.twist(0)[1] < 0
    k.press('up', 0)
    assert k.twist(0)[0] > 0
    k.press('q', 0)
    lin, ang = k.twist(0)
    assert lin > 0 and ang > 0


def test_space_stops_and_gears_change_speed():
    k = DriveKeys(gear=1)
    k.press('w', 0)
    normal = k.twist(0)[0]
    k.press('+', 0)
    k.press('w', 0)
    assert k.twist(0)[0] > normal
    k.press('-', 0)
    k.press('-', 0)
    k.press('w', 0)
    assert k.twist(0)[0] < normal
    k.press(' ', 0)
    assert k.twist(0) == (0.0, 0.0)


def test_cage_keys_stop_the_robot():
    k = DriveKeys()
    k.press('w', 0)
    assert k.press('B', 0) == 'cage_large' and k.twist(0.1) == (0.0, 0.0)   # hold still: the net pulls in
    assert k.press('C', 0) == 'cage_small' and k.twist(2.0) == (0.0, 0.0)


def test_release_and_tuck_keys_stop_the_robot():
    k = DriveKeys()
    k.press('w', 0)
    assert k.press('r', 0) == 'release' and k.twist(0) == (0.0, 0.0)
    assert k.press('T', 0) == 'stow' and k.twist(0) == (0.0, 0.0)
    assert k.press('j', 0) is None          # an unused key does nothing


def test_autopilot_keys_and_taking_control_back():
    k = DriveKeys()
    k.press('w', 0)
    assert k.press('2', 0) == 'auto:deliver_large' and k.twist(0) == (0.0, 0.0)
    assert k.press('1', 0) == 'auto:deliver_small'
    assert k.press('3', 0) == 'auto:deliver_cylinder'
    assert k.press('4', 0) == 'auto:deliver_all'
    assert DriveKeys.takes_control('W') and DriveKeys.takes_control(' ') and DriveKeys.takes_control('up')
    assert not DriveKeys.takes_control('c') and not DriveKeys.takes_control('4')


def test_go_keys_and_turn_limit_while_carrying():
    k = DriveKeys()
    assert k.press('5', 0) == 'auto:go_bay' and k.press('0', 0) == 'auto:go_home'
    k.press('d', 0)
    assert abs(k.twist(0, turn_limit=0.45)[1]) <= 0.45 < abs(k.twist(0)[1])


# ---------------------------------------------------------------- side web wings
def test_wings_close_round_the_big_sphere_without_touching_it():
    d = geo.wing_closed_dir()
    assert 0.004 < geo.wing_gap(d) < 0.015                 # holds it at the sides, does not squeeze
    # the swing from folded to closed never passes through the sphere
    assert min(geo.wing_gap(a / 10) for a in range(int(d * 10) + 1, 1801)) > 0.004
    # a sideways slide of more than ~1.5 cm is stopped by the wing
    tip = geo.wing_tip(d)
    centre = (geo.seat_x(geo.LARGE_RADIUS), 0.015)
    assert geo._seg_point(geo.WING_HINGE, tip, centre) - geo.LARGE_RADIUS - geo.WING_T / 2 < 0


def test_wings_folded_fit_the_footprint_and_open_wings_fit_the_bay():
    tip = geo.wing_tip(180.0)
    assert -0.25 < tip[0] and geo.WING_HINGE[1] + geo.WING_T / 2 < 0.25
    r = geo.wing_tip(geo.WING_RELEASE_DIR)
    assert r[1] + geo.WING_T / 2 < 0.50 - 0.03              # inside the bay walls (inner face 0.5 m)
    assert geo.wing_gap(geo.WING_RELEASE_DIR) > 0.02          # clear of the sphere
    assert r[0] < geo.seat_x(geo.LARGE_RADIUS)                 # tip behind its widest point: backing out can't drag it
    assert geo.WING_Z[0] < 0.30 < geo.WING_Z[1] < 0.37         # covers the equator, below the LiDAR plane


def test_wing_tips_ring_the_front_of_the_big_sphere_without_touching_it():
    qw, qt = geo.wing_joints('closed')[0], geo.tip_closed_angle()
    assert 0.004 < geo.tip_gap(qw, qt) < 0.015
    # the wing swings in from folded with the tip already open: the tip never runs into the sphere
    assert min(geo.tip_gap(qw * k / 100, qt) for k in range(101)) > 0.004
    # opened for release the tip is well clear of the sphere
    assert geo.tip_gap(geo.wing_joints('release')[0], qt) > 0.05
    # the side gap that let the sphere roll out forwards-sideways is closed: a 2 cm slide in any direction
    # from 30 to 120 deg (left side) runs into the wing or the tip
    cx = geo.seat_x(geo.LARGE_RADIUS)
    wing = (geo.WING_HINGE, geo.wing_tip(geo.wing_closed_dir()))
    tip = geo.tip_segment(qw, qt)
    for deg in range(30, 121, 5):
        a = math.radians(deg)
        c = (cx + 0.02 * math.cos(a), 0.02 * math.sin(a))
        clear = min(geo._seg_point(*wing, c), geo._seg_point(*tip, c)) - geo.LARGE_RADIUS - geo.WING_T / 2
        assert clear < 0.0 or deg < 45, deg            # (below 45 deg the net's side arm holds it)


def test_folded_wing_tips_fit_the_footprint():
    a, b = geo.tip_segment(0.0, 0.0)
    assert max(abs(a[1]), abs(b[1])) + geo.WING_T / 2 < 0.25 and min(a[0], b[0]) > -0.25
    assert max(a[0], b[0]) < geo.WING_HINGE[0]


class FakeWings:
    def __init__(self, speed=1.5, stop_at=None):
        self.pos, self.speed, self.stop_at = [0.0, 0.0, 0.0, 0.0], speed, stop_at   # wings L R, tips L R
        self.trace = []

    def step(self, target, dt):
        for i, t in enumerate(target):
            self.pos[i] += max(-self.speed * dt, min(self.speed * dt, t - self.pos[i]))
            if i < 2 and self.stop_at is not None and abs(self.pos[i]) > self.stop_at:      # a wall
                self.pos[i] = self.stop_at * (1 if self.pos[i] > 0 else -1)
        self.trace.append(tuple(self.pos))


def run_web(cage, joints, wings, action, seconds=15.0, dt=0.05, t0=0.0):
    t = t0
    cage.update(tuple(joints.pos), tuple(wings.pos), t)
    ok, _ = cage.request(action, tuple(joints.pos), tuple(wings.pos), t)
    assert ok
    states = []
    while t < t0 + seconds:
        target, wt = cage.update(tuple(joints.pos), tuple(wings.pos), t)
        if not states or states[-1] != cage.state:
            states.append(cage.state)
        joints.step(target, dt)
        wings.step(wt, dt)
        t += dt
    return states, t


def test_big_sphere_caged_then_wings_closed_then_released_then_folded():
    cage, joints, wings = WebCage(), FakeCage(), FakeWings()
    states, t = run_web(cage, joints, wings, 'cage_large')
    caged_at = next(i for i, s in enumerate(states) if s.startswith(CAGED_LARGE))
    assert any('closing the side wings' in s for s in states[:caged_at])      # CAGED only after the wings
    assert states[-1].startswith(CAGED_LARGE) and 'side wings closed' in states[-1]
    assert wings.pos == pytest.approx(list(geo.wing_joints('closed')), abs=0.05)
    states, t = run_web(cage, joints, wings, 'release', t0=t)
    assert 'opening the side wings' in states[0] and states[-1].startswith(OPEN)
    assert wings.pos == pytest.approx(list(geo.wing_joints('release')), abs=0.05)
    states, t = run_web(cage, joints, wings, 'stow', t0=t)
    assert states[-1].startswith(STOWED) and wings.pos == pytest.approx([0.0] * 4, abs=0.05)


def test_small_objects_leave_the_wings_folded():
    cage, joints, wings = WebCage(), FakeCage(), FakeWings()
    states, _ = run_web(cage, joints, wings, 'cage_small')
    assert states[-1].startswith(CAGED_SMALL) and wings.pos == [0.0] * 4
    assert not any('wings' in s for s in states)


def test_tips_open_before_the_wings_swing_and_fold_after_they_are_back():
    cage, joints, wings = WebCage(), FakeCage(), FakeWings()
    states, t = run_web(cage, joints, wings, 'cage_large')
    assert any('opening the tips' in s for s in states)
    qt = geo.tip_closed_angle()
    for wl, _, tl, _ in wings.trace:
        if abs(wl) > 0.1:                      # wing on its way round: the tip is already open
            assert tl == pytest.approx(qt, abs=0.06)
    wings.trace.clear()
    run_web(cage, joints, wings, 'stow', t0=t)
    for wl, _, tl, _ in wings.trace:
        if abs(tl) < qt - 0.06:                # tip folding: the wing is already back
            assert abs(wl) < 0.06


def test_a_blocked_wing_does_not_stop_the_cage():
    cage, joints, wings = WebCage(), FakeCage(), FakeWings(stop_at=1.2)      # a wall half-way through the swing
    states, _ = run_web(cage, joints, wings, 'cage_large')
    assert states[-1].startswith(CAGED_LARGE) and 'blocked' in states[-1]


def test_z_key_asks_for_a_restart_and_stops_the_robot():
    k = DriveKeys()
    k.press('w', 0.0)
    assert k.press('z', 0.1) == 'tool:restart' and k.twist(0.1) == (0.0, 0.0)


def test_x_key_asks_for_a_shuffle_and_stops_the_robot():
    k = DriveKeys()
    k.press('w', 0.0)
    assert k.press('x', 0.1) == 'tool:shuffle' and k.twist(0.1) == (0.0, 0.0)


def test_console_knows_when_a_drive_key_is_held():
    from bay_pusher.console_keys import DriveKeys
    k = DriveKeys(hold_timeout=0.6)
    assert not k.holding(0.0)
    k.press('w', 1.0)
    assert k.holding(1.3)                  # key repeat keeps it held
    assert not k.holding(1.7)              # let go: no repeat for longer than hold_timeout
    k.press('w', 2.0)
    k.press(' ', 2.1)
    assert not k.holding(2.2)              # space stops at once
    k.press('+', 3.0)
    assert not k.holding(3.1)              # a gear change is not driving


def test_a_blocked_wing_holds_where_it_got_to_instead_of_pushing_on():
    """v11q: the wings are stronger now - one pressing on a wall must not lean on the robot for ever."""
    cage, joints, wings = WebCage(), FakeCage(), FakeWings(stop_at=1.2)
    states, _ = run_web(cage, joints, wings, 'cage_large')
    assert states[-1].startswith('CAGED_LARGE') and 'blocked' in states[-1]
    assert cage.wing_target[:2] == pytest.approx(wings.pos[:2], abs=0.02)      # target = where it stopped


def test_a_wing_stopped_by_the_off_centre_sphere_keeps_pushing_to_centre_it():
    """v11r: video - the sphere sat a bit off-centre, one wing touched it short of closed and gave up,
    leaving a gap in the ring.  Stopped close to its target = the sphere: keep pushing."""
    import bay_pusher.cage_geometry as geo
    closed = geo.wing_joints('closed')
    cage, joints, wings = WebCage(), FakeCage(), FakeWings(stop_at=abs(closed[0]) - 0.15)   # 0.15 rad short
    states, _ = run_web(cage, joints, wings, 'cage_large')
    assert states[-1].startswith('CAGED_LARGE')
    assert cage.wing_target[:2] == pytest.approx(closed[:2], abs=1e-6)       # still pushing to closed
