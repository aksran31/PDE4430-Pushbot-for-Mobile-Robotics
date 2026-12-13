"""Unit tests for the web cage logic (no ROS or Gazebo needed).

    cd ~/ros2_ws/src/PDE4430-Pushbot-for-Mobile-Robotics
    python3 -m pytest test/ -v
"""
import pytest

from bay_pusher import cage_geometry as geo
from bay_pusher.cage_sequencer import (BLOCKED, CAGED_LARGE, CAGED_SMALL, MOVING, OPEN, STOWED,
                                       STUCK, CageSequencer)
from bay_pusher.console_keys import DriveKeys


# ------------------------------------------------------------------ geometry
def test_objects_seat_on_the_centre_line_in_order():
    assert geo.seat_x(0.10) == pytest.approx(0.247, abs=0.002)
    assert geo.seat_x(0.30) == pytest.approx(0.465, abs=0.002)


def test_cage_poses_match_the_urdf_check():
    # same numbers that tools/check_footprint.py measures on the real URDF
    b1, b2, g = geo.cage_joints('large')
    assert b1 == b2 and b1 + b2 == pytest.approx(0.587, abs=0.002) and g == pytest.approx(0.40)
    b1, b2, g = geo.cage_joints('small')
    assert b1 + b2 == pytest.approx(0.169, abs=0.002) and g == pytest.approx(0.59)


def test_cage_poses_are_within_joint_limits():
    for kind in geo.OBJECTS:
        b1, b2, g = geo.cage_joints(kind)
        assert 0 <= b1 <= geo.BOOM_STROKE and 0 <= b2 <= geo.BOOM_STROKE
        assert 0 <= g <= geo.GATE_DROP_MAX


def test_cylinder_is_held_below_its_centre_of_mass():
    assert geo.OBJECTS['small'].hold_z < 0.20


# ------------------------------------------------------------------ sequencer, with a fake cage
class FakeCage:
    """Joints move towards the target at ``speed`` m/s, except the gate stops at ``gate_floor``."""

    def __init__(self, speed=0.3, gate_floor=None, boom_stuck=False):
        self.pos = [0.0, 0.0, 0.0]
        self.speed, self.gate_floor, self.boom_stuck = speed, gate_floor, boom_stuck

    def step(self, target, dt):
        if target is None:
            return
        for i, t in enumerate(target):
            if i < 2 and self.boom_stuck:
                continue
            d = max(-self.speed * dt, min(self.speed * dt, t - self.pos[i]))
            self.pos[i] += d
        if self.gate_floor is not None:
            self.pos[2] = min(self.pos[2], self.gate_floor)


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


def test_cage_large_raises_then_extends_then_drops():
    seq, cage = CageSequencer(), FakeCage()
    targets = run(seq, cage, 'cage_large')
    assert seq.state == CAGED_LARGE
    gate_values = [t[2] for t in targets]
    # the gate only goes down in the LAST target, after the boom is already out
    assert gate_values[:-1] == [0.0] * (len(targets) - 1)
    assert targets[-2][:2] == targets[-1][:2]
    assert cage.pos[2] == pytest.approx(geo.cage_joints('large')[2], abs=0.01)


def test_release_only_lifts_the_gate():
    seq, cage = CageSequencer(), FakeCage()
    run(seq, cage, 'cage_small')
    assert seq.state == CAGED_SMALL
    boom_before = cage.pos[:2]
    run(seq, cage, 'release')
    assert seq.state == OPEN
    assert cage.pos[2] == pytest.approx(0.0, abs=0.01) and cage.pos[:2] == boom_before


def test_stow_returns_to_the_spawn_pose():
    seq, cage = CageSequencer(), FakeCage()
    run(seq, cage, 'cage_large')
    run(seq, cage, 'stow')
    assert seq.state == STOWED and max(abs(v) for v in cage.pos) < 0.011


def test_gate_landing_on_an_object_lifts_back_up():
    # object not seated: the gate stops halfway down (it is sitting on the sphere)
    seq, cage = CageSequencer(), FakeCage(gate_floor=0.2)
    targets = run(seq, cage, 'cage_large')
    assert seq.state == BLOCKED
    assert targets[-1][2] == 0.0                       # last command: gate fully up
    assert cage.pos[2] == pytest.approx(0.0, abs=0.01)


def test_gate_stopping_just_short_counts_as_caged():
    # gate ends 2 cm above its target (e.g. resting on a bump): still a cage, not a failure
    seq, cage = CageSequencer(), FakeCage(gate_floor=geo.cage_joints('large')[2] - 0.02)
    run(seq, cage, 'cage_large')
    assert seq.state == CAGED_LARGE


def test_boom_that_cannot_move_is_reported_and_held():
    seq, cage = CageSequencer(), FakeCage(boom_stuck=True)
    targets = run(seq, cage, 'cage_large')
    assert seq.state == STUCK
    assert targets[-1] == pytest.approx(tuple(cage.pos))   # holds where it is


def test_requests_are_refused_without_joint_states_or_with_bad_names():
    seq = CageSequencer()
    assert seq.request('cage_large', None, 0.0)[0] is False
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
    k.press('s', 0); assert k.twist(0)[0] < 0
    k.press('a', 0); assert k.twist(0) [1] > 0 and k.twist(0)[0] == 0
    k.press('D', 0); assert k.twist(0)[1] < 0      # caps lock does not matter
    k.press('up', 0); assert k.twist(0)[0] > 0
    k.press('q', 0); lin, ang = k.twist(0); assert lin > 0 and ang > 0


def test_space_stops_and_gears_change_speed():
    k = DriveKeys(gear=1)
    k.press('w', 0); normal = k.twist(0)[0]
    k.press('+', 0); k.press('w', 0); assert k.twist(0)[0] > normal
    k.press('-', 0); k.press('-', 0); k.press('w', 0); assert k.twist(0)[0] < normal
    k.press(' ', 0); assert k.twist(0) == (0.0, 0.0)


def test_cage_keys_stop_the_robot_and_return_commands():
    k = DriveKeys()
    k.press('w', 0)
    assert k.press('2', 0) == 'cage_large' and k.twist(0) == (0.0, 0.0)
    assert k.press('1', 0) == 'cage_small'
    assert k.press('R', 0) == 'release'
    assert k.press('t', 0) == 'stow'
    assert k.press('x', 0) is None
