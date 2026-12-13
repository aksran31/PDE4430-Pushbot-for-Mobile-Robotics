"""Autopilot tests in a simulated copy of the assessment arena (no ROS, no Gazebo).

The fake world uses the real layout (assessment_bay/scripts/bay_layout.py) converted to the ODOM frame
(robot starts at the origin facing +x; world (x, y) -> odom (y + 2.6, -x)):
  * the robot moves exactly as commanded;
  * the camera sees an object inside its 80 deg view, between 0.45 m and 8 m away;
  * the LiDAR returns points on the pillars, walls, bay walls and the tall objects;
  * the V pushes an object it reaches; the cage holds it once closed; release lets it go.
The tests check that nothing is ever hit, and that objects end up inside the bay.
"""
import math

import pytest

from bay_pusher.autopilot import (DONE, FAILED, SEAT_X, Bay, DeliverController, FetchController, GoPlace,
                                  Mission, TILT_LIMIT, avoid, cargo_present, seated_by_lidar, tilt_angle,
                                  to_robot, world_to_map, wrap)

# ---- the arena in the odom frame -------------------------------------------------------------
PILLARS = [(3.8, 1.5, 0.15), (1.1, -1.0, 0.25), (3.6, -1.8, 0.10), (1.8, 1.2, 0.175), (3.2, 2.6, 0.20),
           (0.1, 2.8, 0.125), (0.6, -2.5, 0.225), (-0.6, 0.5, 0.15), (4.1, -3.0, 0.175)]
OBJECTS = {'large_sphere': (2.6, -2.2), 'small_sphere': (1.1, 2.2), 'cylinder': (5.1, 2.5)}
RAD = {'large_sphere': 0.30, 'small_sphere': 0.10, 'cylinder': 0.10}
# walls as segments (x0, y0, x1, y1): arena, and the bay (opening at x = 4.2, facing +x, 1.0 m wide)
WALLS = [(-1.35, -3.95, 6.55, -3.95), (-1.35, 3.95, 6.55, 3.95), (-1.35, -3.95, -1.35, 3.95),
         (6.55, -3.95, 6.55, 3.95),
         (4.2, 0.55, 5.45, 0.55), (4.2, -0.55, 5.45, -0.55), (5.45, -0.6, 5.45, 0.6)]
BAY = dict(start_pose_world=(0.0, -2.6, math.pi / 2), opening_world=(0.0, 1.6), into_bay_heading_world=math.pi / 2)
LOOKOUTS_WORLD = [(0.0, -1.0), (2.6, -1.0), (2.6, 1.0), (0.0, 0.3), (-2.4, 1.6), (-2.5, -0.8)]   # = params.yaml
LOOKOUTS = [world_to_map(BAY['start_pose_world'], p) for p in LOOKOUTS_WORLD]


def seg_dist(px, py, x0, y0, x1, y1):
    dx, dy = x1 - x0, y1 - y0
    t = max(0.0, min(1.0, ((px - x0) * dx + (py - y0) * dy) / (dx * dx + dy * dy)))
    return math.hypot(x0 + t * dx - px, y0 + t * dy - py)


class Arena:
    def __init__(self, objects=None, pillars=PILLARS, camera_range=8.0):
        self.camera_range = camera_range
        self.pose = [0.0, 0.0, 0.0]
        self.obj = {k: list(v) for k, v in (objects or OBJECTS).items()}
        self.pillars = pillars
        self.cage_state, self.caged, self._pending = 'STOWED | ready', None, None
        self.hits = []

    # sensors -----------------------------------------------------------------------------------
    def rel(self, p):
        return to_robot(self.pose, p)

    def camera(self):
        out = {}
        for name, p in self.obj.items():
            rx, ry = self.rel(p)
            if 0.45 < rx < self.camera_range and abs(math.atan2(ry, rx)) < math.radians(38) and name != self.caged:
                out[name] = (rx, ry)
        return out

    def lidar(self):
        pts = []
        circles = list(self.pillars) + [(*self.obj[n], 0.29 if n == 'large_sphere' else 0.1)
                                        for n in ('large_sphere', 'cylinder') if n in self.obj]
        for cx, cy, r in circles:
            for k in range(36):
                a = 2 * math.pi * k / 36
                pts.append((cx + r * math.cos(a), cy + r * math.sin(a)))
        for x0, y0, x1, y1 in WALLS:
            n = int(math.hypot(x1 - x0, y1 - y0) / 0.05) + 1
            pts += [(x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n) for i in range(n + 1)]
        out = []
        for p in pts:
            rx, ry = self.rel(p)
            if 0.12 < math.hypot(rx, ry) < 6.0:
                out.append((rx, ry))
        return out

    # physics -----------------------------------------------------------------------------------
    def command(self, cmd, t):
        if cmd:
            self._pending = (cmd, t)

    def move(self, lin, ang, dt, t):
        x, y, yaw = self.pose
        yaw += ang * dt
        x, y = x + lin * math.cos(yaw) * dt, y + lin * math.sin(yaw) * dt
        self.pose = [x, y, yaw]
        c, s = math.cos(yaw), math.sin(yaw)
        # cage actions take a moment
        if self._pending and t - self._pending[1] > 1.5:
            cmd = self._pending[0]
            self._pending = None
            if cmd.startswith('cage'):
                # pull-in cage: the net drops up to 15 cm beyond the seat and draws the object into the V
                near = [n for n, p in self.obj.items() if abs(self.rel(p)[1]) < 0.15
                        and -0.03 < self.rel(p)[0] - SEAT_X[n] < 0.15]
                self.caged = near[0] if near else None
                self.cage_state = ('CAGED_LARGE | done' if cmd == 'cage_large' else 'CAGED_SMALL | done') \
                    if near else 'BLOCKED | net blocked'
            elif cmd == 'release':
                self.caged, self.cage_state = None, 'OPEN | done'
            elif cmd == 'stow':
                self.cage_state = 'STOWED | done'
        for name, p in self.obj.items():
            rx, ry = self.rel(p)
            if name == self.caged or (rx < SEAT_X[name] and rx > 0 and abs(ry) < 0.22):
                rx, ry = SEAT_X[name], (0.0 if name == self.caged else ry * 0.9)    # pushed by the V
                self.obj[name] = [x + c * rx - s * ry, y + s * rx + c * ry]
        # collisions: robot body (circle 0.24 m) and the caged object against pillars and walls
        bodies = [(x, y, 0.24)]
        if self.caged:
            bodies.append((*self.obj[self.caged], RAD[self.caged]))
        for bx, by, br in bodies:
            for px, py, pr in self.pillars:
                if math.hypot(bx - px, by - py) < br + pr - 0.01:
                    self.hits.append(('pillar', round(px, 1), round(py, 1)))
            for w in WALLS:
                if seg_dist(bx, by, *w) < br - 0.01:
                    self.hits.append(('wall', w))


def run(controller, arena, seconds, dt=0.05, event=None):
    t = 0.0
    while t < seconds and controller.state not in (DONE, FAILED):
        for name, rel in arena.camera().items():
            if isinstance(controller, Mission):
                controller.observe_object(name, tuple(arena.pose), rel, t)
            elif isinstance(controller, FetchController) and name == controller.target:
                controller.observe(tuple(arena.pose), rel, t)
        points = arena.lidar()
        cargo = ''
        carrying = getattr(controller, 'carrying', None) or (
            controller.target if isinstance(controller, DeliverController) else None)
        if carrying:                       # what the cargo monitor in the ROS node would report
            cam = [arena.caged] if arena.caged else []
            cargo = 'OK' if cargo_present(carrying, points, cam) else 'LOST'
        lin, ang, cmd = controller.step(tuple(arena.pose), t, arena.cage_state, points, cargo)
        arena.command(cmd, t)
        arena.move(lin, ang, dt, t)
        if event:
            event(arena, controller, t)
        t += dt
    return t


def in_bay(p, r):
    return 4.2 + 0.05 + r < p[0] < 5.45 and abs(p[1]) < 0.55


# ---- tests ------------------------------------------------------------------------------------
def test_avoid_turns_away_from_an_obstacle_and_ignores_the_target():
    turn, scale, blocked = avoid([(0.8, 0.15)])            # obstacle ahead, slightly left
    assert turn < 0 and scale < 1 and not blocked
    turn, _, _ = avoid([(0.8, 0.15)], ignore=(0.8, 0.15, 0.3))
    assert turn == 0.0
    assert avoid([(0.33, 0.0)])[2]                          # right in front of us: blocked


def test_bay_from_the_world_map():
    bay = Bay.from_world(**BAY)
    assert bay.opening == pytest.approx((4.2, 0.0)) and bay.heading == pytest.approx(0.0)
    assert bay.observe_strip((3.0, 0.0, 0.0), (1.2, 0.1)) is True        # near the map: used
    assert bay.opening[1] == pytest.approx(0.03, abs=0.01)
    assert bay.observe_strip((3.0, 0.0, 0.0), (1.2, 2.0)) is False       # far off: ignored


@pytest.mark.parametrize('target', ['large_sphere', 'small_sphere', 'cylinder'])
def test_fetch_each_object_from_the_start_without_hitting_anything(target):
    arena, ctl = Arena(), FetchController(target)
    run(ctl, arena, 200)
    assert ctl.state == DONE, ctl.message
    assert arena.caged == target
    assert not arena.hits, arena.hits[:3]


def test_deliver_a_caged_small_sphere_into_the_bay():
    arena = Arena(objects={'small_sphere': (1.747, 0.3)})
    arena.pose = [1.5, 0.3, 0.0]                   # clear of every pillar, small sphere caged in front
    arena.caged, arena.cage_state = 'small_sphere', 'CAGED_SMALL | done'
    ctl = DeliverController('small_sphere', Bay.from_world(**BAY))
    run(ctl, arena, 200)
    assert ctl.state == DONE, ctl.message
    assert in_bay(arena.obj['small_sphere'], 0.1)
    assert arena.pose[0] < 4.0                     # backed out of the bay
    assert not arena.hits, arena.hits[:3]


@pytest.mark.parametrize('order', [['large_sphere', 'small_sphere', 'cylinder'],
                                   ['small_sphere', 'cylinder', 'large_sphere'],
                                   ['cylinder', 'large_sphere', 'small_sphere']])
def test_mission_delivers_all_three_in_any_order_without_hitting_anything(order):
    arena, mission = Arena(), Mission(order, Bay.from_world(**BAY))
    t = run(mission, arena, 1500)
    assert mission.state == DONE, (mission.phase, mission.message, t)
    assert sorted(mission.delivered) == sorted(order), mission.message
    assert mission.delivered[0] == 'large_sphere'          # always parked first (at the back)
    for name, r in RAD.items():
        assert in_bay(arena.obj[name], r), (name, arena.obj[name])
    names = list(RAD)
    for i, a in enumerate(names):                  # parked apart, not on top of each other
        for b in names[i + 1:]:
            gap = math.dist(arena.obj[a], arena.obj[b]) - RAD[a] - RAD[b]
            assert gap > 0.02, (a, b, gap)
    assert not arena.hits, arena.hits[:3]


def test_mission_skips_an_object_it_cannot_find():
    arena = Arena(objects={'small_sphere': (1.1, 2.2)})        # the others are not in the arena
    mission = Mission(['large_sphere', 'small_sphere'], Bay.from_world(**BAY))
    run(mission, arena, 1500)
    assert mission.state == DONE
    assert mission.delivered == ['small_sphere'] and mission.skipped == ['large_sphere']


def test_bay_parking_rules():
    bay = Bay.from_world(**BAY)
    assert bay.slot('large_sphere') == (0.80, 0.0)
    bay.contents = ['large_sphere']
    assert bay.slot('small_sphere') == (0.30, 0.22) and bay.parking_problem('cylinder') is None
    bay.contents = ['cylinder']
    assert bay.parking_problem('large_sphere') is not None             # would trap the other corner
    bay.contents = ['cylinder', 'small_sphere']
    assert bay.slot('large_sphere') == (0.45, 0.0) and bay.parking_problem('large_sphere') is None


def test_search_moves_to_lookouts_when_the_object_is_out_of_sight():
    # short-sighted camera (2.5 m): from the start pad the cylinder (5.1, 2.5) cannot be seen
    arena = Arena(camera_range=2.5)
    ctl = FetchController('cylinder', lookouts=LOOKOUTS)
    run(ctl, arena, 600)
    assert ctl.state == DONE, ctl.message
    assert arena.caged == 'cylinder' and not arena.hits, arena.hits[:3]


def test_lidar_sees_the_cylinder_and_big_sphere_seated_in_the_v():
    seat = SEAT_X['cylinder'] - 0.10                 # near face of the cylinder
    pts = [(seat + 0.01, y) for y in (-0.04, -0.02, 0.0, 0.02, 0.04)]
    assert seated_by_lidar('cylinder', pts) and cargo_present('cylinder', pts)
    assert not seated_by_lidar('cylinder', [(1.5, 0.0)]) and not cargo_present('cylinder', [])
    assert cargo_present('small_sphere', [], camera_sees=['small_sphere'])   # small one: camera only


def test_lost_cargo_is_detected_and_fetched_again():
    arena = Arena()
    dropped = {'done': False}

    def drop_on_the_way(a, m, t):                    # half way to the bay the big sphere falls out
        if not dropped['done'] and m.carrying == 'large_sphere' and a.pose[1] > -1.0:
            dropped['done'] = True
            a.caged, a.obj['large_sphere'] = None, [a.pose[0] - 0.8, a.pose[1] - 0.6]
    mission = Mission(['large_sphere'], Bay.from_world(**BAY), lookouts=LOOKOUTS)
    run(mission, arena, 1500, event=drop_on_the_way)
    assert dropped['done']
    assert mission.state == DONE and mission.delivered == ['large_sphere'], (mission.phase, mission.message)
    assert in_bay(arena.obj['large_sphere'], 0.30) and not arena.hits


def test_bay_estimate_stays_anchored_to_the_map():
    bay = Bay.from_world(**BAY)
    for _ in range(200):                             # a biased strip sighting, again and again
        bay.observe_strip((3.0, 0.0, 0.0), (1.2, 0.22))
    assert math.dist(bay.opening, bay.map_opening) <= Bay.MAX_SHIFT + 1e-9
    assert bay.observe_strip((3.0, 0.0, 0.0), (1.2, 1.5)) is False


def test_go_home_from_the_far_side_of_the_arena():
    arena = Arena()
    arena.pose = [4.9, 2.0, 2.5]
    ctl = GoPlace('start pad', (0.0, 0.0), 0.0)
    run(ctl, arena, 300)
    assert ctl.state == DONE and math.hypot(*arena.pose[:2]) < 0.15 and abs(wrap(arena.pose[2])) < 0.05
    assert not arena.hits, arena.hits[:3]


def test_walls_seen_on_both_sides_only_inside_the_bay():
    bay = Bay.from_world(**BAY)
    arena = Arena(objects={})
    arena.pose = [4.5, 0.0, 0.0]                     # inside the bay
    assert bay.walls_both_sides(tuple(arena.pose), arena.lidar())
    arena.pose = [2.5, 0.0, 0.0]                     # in front of it, in the open
    assert not bay.walls_both_sides(tuple(arena.pose), arena.lidar())


def test_lidar_corrects_a_bay_position_that_is_30cm_off():
    wrong = dict(BAY, opening_world=(0.3, 1.45))     # the "map" is 30 cm sideways and 15 cm short
    bay = Bay.from_world(**wrong)
    arena = Arena(objects={})
    arena.pose = [2.9, 0.0, 0.0]                     # in front of the bay, walls in view
    for _ in range(4):
        bay.observe_walls(tuple(arena.pose), arena.lidar())
    assert math.dist(bay.opening, (4.2, 0.0)) < 0.08, bay.opening


def test_delivery_works_even_when_the_bay_map_is_30cm_off():
    arena = Arena(objects={'small_sphere': (1.747, 0.3)})
    arena.pose = [1.5, 0.3, 0.0]
    arena.caged, arena.cage_state = 'small_sphere', 'CAGED_SMALL | done'
    ctl = DeliverController('small_sphere', Bay.from_world(**dict(BAY, opening_world=(0.3, 1.45))))
    run(ctl, arena, 300)
    assert ctl.state == DONE, ctl.message
    assert in_bay(arena.obj['small_sphere'], 0.1) and not arena.hits, (arena.obj, arena.hits[:3])


def test_never_releases_outside_the_bay():
    # the "map" is 1.5 m wrong (beyond any correction): the robot must refuse to let go
    arena = Arena(objects={'small_sphere': (1.747, 0.3)})
    arena.pose = [1.5, 0.3, 0.0]
    arena.caged, arena.cage_state = 'small_sphere', 'CAGED_SMALL | done'
    ctl = DeliverController('small_sphere', Bay.from_world(**dict(BAY, opening_world=(1.5, 1.6))))
    run(ctl, arena, 400)
    assert ctl.state == FAILED and 'not releasing' in ctl.message
    assert arena.caged == 'small_sphere'             # still in the cage, not dumped somewhere


def test_tilt_angle_from_the_imu():
    assert tilt_angle(0, 0, 0, 1) == pytest.approx(0.0)                       # upright
    assert tilt_angle(0, 0, math.sin(1.0), math.cos(1.0)) == pytest.approx(0.0, abs=1e-9)   # turned, upright
    roll = math.radians(20)
    assert tilt_angle(math.sin(roll / 2), 0, 0, math.cos(roll / 2)) == pytest.approx(roll)
    assert tilt_angle(math.sin(roll / 2), 0, 0, math.cos(roll / 2)) > TILT_LIMIT


def test_unknown_target_is_rejected():
    with pytest.raises(ValueError):
        FetchController('banana')
