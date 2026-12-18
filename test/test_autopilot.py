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
                                  Mission, TILT_LIMIT, avoid, cargo_present, pick_clicked_object,
                                  rear_blocked, seated_by_lidar, standoff, tilt_angle, to_robot, turn_blocked,
                                  world_to_map, wrap)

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
    def __init__(self, objects=None, pillars=PILLARS, camera_range=8.0, solid=False):
        self.camera_range = camera_range
        self.solid = solid             # walls really stop the robot (instead of only being recorded as hits)
        self.drift = 0.0               # sideways slide of the caged object in the cage (m)
        self.phantom = 0               # this many cage attempts "close" while the object rolls away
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

    def net_hits_wall(self, name):
        """The net goes out 15 cm beyond the object: is a wall or pillar in the way?"""
        x, y, yaw = self.pose
        c, s = math.cos(yaw), math.sin(yaw)
        far = self.rel(self.obj[name])[0] + RAD[name]
        for k in range(9):
            fx = far + 0.15 * k / 8
            for ly in (-0.2, 0.0, 0.2):
                px, py = x + c * fx - s * ly, y + s * fx + c * ly
                if any(seg_dist(px, py, *w) < 0.03 for w in WALLS) or \
                        any(math.hypot(px - qx, py - qy) < qr + 0.03 for qx, qy, qr in self.pillars):
                    return True
        return False

    # physics -----------------------------------------------------------------------------------
    def command(self, cmd, t):
        if cmd:
            self._pending = (cmd, t)

    def blocked_at(self, x, y, yaw):
        """Would the robot (or its caged object) overlap a wall / pillar at this pose?"""
        bodies = [(x, y, 0.24)]
        if self.caged:
            sx, dy = SEAT_X[self.caged], self.drift
            bodies.append((x + math.cos(yaw) * sx - math.sin(yaw) * dy, y + math.sin(yaw) * sx + math.cos(yaw) * dy,
                           RAD[self.caged]))
        return any(seg_dist(bx, by, *w) < br - 0.01 for bx, by, br in bodies for w in WALLS) or \
            any(math.hypot(bx - px, by - py) < br + pr - 0.01 for bx, by, br in bodies for px, py, pr in self.pillars)

    def move(self, lin, ang, dt, t):
        x, y, yaw = self.pose
        yaw += ang * dt
        x, y = x + lin * math.cos(yaw) * dt, y + lin * math.sin(yaw) * dt
        if self.solid and self.blocked_at(x, y, yaw):
            x, y, yaw = self.pose                      # a wall stops it: the wheels spin, nothing moves
        self.pose = [x, y, yaw]
        c, s = math.cos(yaw), math.sin(yaw)
        # cage actions take a moment
        if self._pending and t - self._pending[1] > 1.5:
            cmd = self._pending[0]
            self._pending = None
            if cmd.startswith('cage') and self.phantom > 0:
                self.phantom -= 1          # the object rolls 0.5 m ahead; the net closes on nothing
                n = min(self.obj, key=lambda k: math.hypot(*self.rel(self.obj[k])))
                ox, oy = self.obj[n]
                self.obj[n] = [ox + 0.5 * c, oy + 0.5 * s]
                self.caged = None
                self.cage_state = 'CAGED_LARGE | done' if cmd == 'cage_large' else 'CAGED_SMALL | done'
            elif cmd.startswith('cage'):
                # pull-in cage: the net drops up to 15 cm beyond the seat and draws the object into the V
                near = [n for n, p in self.obj.items() if abs(self.rel(p)[1]) < 0.15
                        and -0.03 < self.rel(p)[0] - SEAT_X[n] < 0.15]
                if near and self.net_hits_wall(near[0]):
                    self.caged, self.cage_state = None, 'STUCK | the boom hit something'
                    near = []
                else:
                    self.caged = near[0] if near else None
                    self.drift = 0.0                   # the pull-in centres it
                    self.cage_state = ('CAGED_LARGE | done' if cmd == 'cage_large' else 'CAGED_SMALL | done') \
                        if near else 'BLOCKED | net blocked'
            elif cmd == 'release':
                self.caged, self.cage_state = None, 'OPEN | done'
            elif cmd == 'stow':
                self.cage_state = 'STOWED | done'
        for name, p in self.obj.items():
            rx, ry = self.rel(p)
            if name == self.caged or (rx < SEAT_X[name] and rx > 0 and abs(ry) < 0.22):
                rx, ry = SEAT_X[name], (self.drift if name == self.caged else ry * 0.9)    # pushed by the V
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
            elif isinstance(controller, (FetchController, DeliverController)) and name == controller.target:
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
            # it rolls off to the side, where the camera can see it (not seeing it is NOT enough to give up)
            x, y, yaw = a.pose
            a.caged, a.obj['large_sphere'] = None, [x + 1.4 * math.cos(yaw + 0.4), y + 1.4 * math.sin(yaw + 0.4)]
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


def test_small_sphere_against_a_wall_is_caged_by_coming_in_along_the_wall():
    arena = Arena(objects={'small_sphere': (2.5, 3.84)})       # touching the arena wall (y = 3.95)
    arena.pose = [2.5, 2.4, math.pi / 2]                        # facing it, straight at the wall
    ctl = FetchController('small_sphere')
    states = set()
    run(ctl, arena, 200, event=lambda a, c, t: states.add(c.state))
    assert 'WALL_IN' in states
    assert ctl.state == DONE, ctl.message
    assert arena.caged == 'small_sphere' and not arena.hits, arena.hits[:3]


def test_cylinder_against_a_wall_too():
    arena = Arena(objects={'cylinder': (-1.24, -1.5)})          # touching the back wall (x = -1.35)
    arena.pose = [0.2, -1.5, math.pi]
    ctl = FetchController('cylinder')
    run(ctl, arena, 200)
    assert ctl.state == DONE, ctl.message
    assert arena.caged == 'cylinder' and not arena.hits, arena.hits[:3]


def test_head_on_at_a_wall_would_have_failed():
    # the stricter arena really blocks the net at a wall (so the test above means something)
    arena = Arena(objects={'small_sphere': (2.5, 3.84)})
    arena.pose = [2.5, 3.84 - SEAT_X['small_sphere'], math.pi / 2]
    arena.command('cage_small', 0.0)
    arena.move(0.0, 0.0, 0.05, 2.0)
    assert arena.cage_state.startswith('STUCK')


def test_object_jammed_in_a_corner_is_reported_not_rammed():
    arena = Arena(objects={'small_sphere': (6.43, 3.83)})       # corner of two arena walls
    arena.pose = [5.4, 2.8, math.atan2(1.03, 1.03)]
    ctl = FetchController('small_sphere')
    run(ctl, arena, 200)
    assert ctl.state == FAILED and 'corner' in ctl.message
    assert not arena.hits


def test_sphere_that_rolls_back_out_of_the_bay_is_fetched_again():
    arena = Arena()
    rolled = {'done': False}

    def roll_out(a, m, t):                           # just after release, the small sphere rolls out
        cur = m.current
        if not rolled['done'] and isinstance(cur, DeliverController) and cur.target == 'small_sphere' \
                and cur.state == 'EXIT':
            rolled['done'] = True
            a.obj['small_sphere'] = [4.0, 0.6]     # in front of the opening
    mission = Mission(['small_sphere'], Bay.from_world(**BAY), lookouts=LOOKOUTS)
    run(mission, arena, 1500, event=roll_out)
    assert rolled['done']
    assert mission.state == DONE and mission.delivered == ['small_sphere'], (mission.phase, mission.message)
    assert in_bay(arena.obj['small_sphere'], 0.10) and not arena.hits, arena.hits[:3]


def test_click_picks_the_nearest_remembered_object_or_the_floor():
    known = {'large_sphere': (2.0, 1.0), 'small_sphere': (2.3, 1.0)}
    assert pick_clicked_object((2.05, 1.1), known) == 'large_sphere'
    assert pick_clicked_object((2.28, 0.95), known) == 'small_sphere'
    assert pick_clicked_object((0.0, 0.0), known) is None                 # the floor -> just go there
    assert standoff((0, 0, 0), (3.0, 4.0), 1.0) == pytest.approx((2.4, 3.2))


def test_clicked_object_out_of_camera_range_is_found_and_delivered():
    # short-sighted camera: from the start the cylinder cannot be seen, but the click says where it was
    arena = Arena(camera_range=2.5)
    mission = Mission(['cylinder'], Bay.from_world(**BAY), hint=(5.1, 2.5))   # no look-outs at all
    states = []
    run(mission, arena, 1500, event=lambda a, m, t: states.append(m.phase))
    assert any('ROAM' in p for p in states[:5])                    # went straight towards the click
    assert mission.state == DONE and mission.delivered == ['cylinder'], (mission.phase, mission.message)
    assert in_bay(arena.obj['cylinder'], 0.10) and not arena.hits, arena.hits[:3]


def test_clicked_floor_point_is_reached_and_an_unreachable_one_gives_up():
    arena = Arena()
    go = GoPlace('clicked point', (2.6, 1.8), None)
    run(go, arena, 120)
    assert go.state == DONE and math.dist(arena.pose[:2], (2.6, 1.8)) < 0.15 and not arena.hits
    stuck = GoPlace('clicked point', (1.1, -1.0), None, timeout=30.0)      # inside a pillar
    run(stuck, Arena(), 60)
    assert stuck.state == FAILED


def test_turn_check_only_looks_where_the_cage_will_swing():
    carry = SEAT_X['large_sphere'] + 0.30
    wall_on_right = [(x / 10, -0.45) for x in range(-3, 9)]
    assert not turn_blocked(wall_on_right, carry, math.pi / 2)          # turning left, away from it: fine
    assert turn_blocked(wall_on_right, carry, -math.pi / 2)             # turning right, into it: no
    assert rear_blocked([(-0.3, 0.0)]) and not rear_blocked([(0.5, 0.0)])


def test_boxed_in_corner_with_the_big_sphere_still_gets_to_the_bay():
    # v6 froze here: backing up "to make room for the turn" against the wall behind, for ever
    arena = Arena(objects={'large_sphere': (0, 0)}, solid=True)
    arena.pose = [-1.0, 3.70, -math.pi / 2]                  # tail against the north wall, west wall on its right
    arena.caged, arena.cage_state = 'large_sphere', 'CAGED_LARGE | done'
    arena.obj['large_sphere'] = [-1.0, 3.70 - SEAT_X['large_sphere']]
    assert not arena.blocked_at(*arena.pose)
    from bay_pusher import autopilot as ap
    old_style = any(math.hypot(px, py) < SEAT_X['large_sphere'] + 0.45 and px > -0.30 and
                    not (0 < px < SEAT_X['large_sphere'] + 0.38 and abs(py) < 0.36) for px, py in arena.lidar())
    assert old_style and rear_blocked(arena.lidar())         # v6: "sweep blocked" + can't back up = frozen
    assert hasattr(ap, 'turn_blocked')
    ctl = DeliverController('large_sphere', Bay.from_world(**BAY))
    run(ctl, arena, 300)
    assert ctl.state == DONE, (ctl.state, ctl.message, arena.pose)
    assert in_bay(arena.obj['large_sphere'], 0.30)


def test_never_lets_go_just_because_the_cargo_check_cannot_see_it():
    # the camera can't see the small sphere behind the V cradle: "NOT SEEN" the whole way must not drop it
    arena = Arena(objects={'small_sphere': (1.747, 0.3)})
    arena.pose = [1.5, 0.3, 0.0]
    arena.caged, arena.cage_state = 'small_sphere', 'CAGED_SMALL | done'
    ctl = DeliverController('small_sphere', Bay.from_world(**BAY))
    t = 0.0
    while t < 200 and ctl.state not in (DONE, FAILED):
        lin, ang, cmd = ctl.step(tuple(arena.pose), t, arena.cage_state, arena.lidar(), 'NOT SEEN')
        assert cmd != 'release' or ctl.state == 'RELEASE', ctl.state
        arena.command(cmd, t)
        arena.move(lin, ang, 0.05, t)
        t += 0.05
    assert ctl.state == DONE and in_bay(arena.obj['small_sphere'], 0.1), ctl.message


def test_scattered_points_near_an_object_are_not_taken_for_a_wall():
    from bay_pusher.autopilot import wall_behind
    obj = (1.0, 0.0)
    pillar = [(1.45 + 0.15 * math.cos(a), 0.35 + 0.15 * math.sin(a)) for a in [k * 0.3 for k in range(-6, 6)]]
    assert wall_behind(obj, 0.10, pillar) is None
    wall = [(1.15, y / 20) for y in range(-16, 17)]
    assert wall_behind(obj, 0.10, wall) is not None


def test_net_is_not_dropped_on_an_off_centre_object_it_re_aims_instead():
    # the tip-over: the big sphere 15 deg off to one side when the net came down
    arena, ctl = Arena(), FetchController('large_sphere')
    seen = {'injected': False, 'states': []}

    def off_centre_glimpse(a, c, t):
        seen['states'].append(c.state)
        if c.state == 'COMMIT' and not seen['injected']:
            seen['injected'] = True                           # it rolls 16 cm to the left of the robot
            x, y, yaw = a.pose
            ox, oy = a.obj['large_sphere']
            a.obj['large_sphere'] = [ox - 0.16 * math.sin(yaw), oy + 0.16 * math.cos(yaw)]
    run(ctl, arena, 300, event=off_centre_glimpse)
    st = seen['states']
    assert seen['injected'] and 'BACKOFF' in st
    assert 'CAGE' not in st[:st.index('BACKOFF')]              # no net dropped before re-aiming
    assert ctl.state == DONE and arena.caged == 'large_sphere' and not arena.hits, ctl.message


def test_cage_that_closed_on_nothing_is_lifted_and_tried_again():
    arena, ctl = Arena(), FetchController('large_sphere')
    arena.phantom = 1
    states = []
    run(ctl, arena, 300, event=lambda a, c, t: states.append(c.state))
    assert 'UNCAGE' in states and ctl.state == DONE and arena.caged == 'large_sphere', ctl.message
    assert not arena.hits


def test_objects_already_in_the_bay_are_never_fetched():
    bay = Bay.from_world(**BAY)
    inside = bay.point(0.6, 0.0)
    assert bay.contains(inside) and not bay.contains(bay.point(-0.5, 0.0))
    arena = Arena(objects={'large_sphere': inside})
    arena.pose = [3.0, 0.0, 0.0]                          # looking straight into the bay at it
    mission = Mission(['large_sphere'], bay)
    run(mission, arena, 120)
    assert mission.delivered == [] and arena.caged is None        # it never went in after it


@pytest.mark.parametrize('start', [None, (1.8, -0.3), (5.6, -2.8)])
def test_big_sphere_is_picked_up_facing_the_bay_line_and_only_let_go_in_the_bay(start):
    objects = dict(OBJECTS)
    if start:
        objects['large_sphere'] = start
    arena = Arena(objects={'large_sphere': objects['large_sphere']})
    mission = Mission(['large_sphere'], Bay.from_world(**BAY), lookouts=LOOKOUTS)
    seen = {'states': [], 'release_at': []}

    def watch(a, m, t):
        seen['states'].append(m.phase)
        if a.caged is None and seen.get('was') == 'large_sphere':
            seen['release_at'].append(tuple(a.obj['large_sphere']))
        seen['was'] = a.caged
    run(mission, arena, 2500, event=watch)
    assert mission.state == DONE and mission.delivered == ['large_sphere'], (mission.phase, mission.message)
    assert in_bay(arena.obj['large_sphere'], 0.30) and not arena.hits, arena.hits[:3]
    assert any('WALL_LINEUP' in p for p in seen['states'])          # lined up behind it first
    assert len(seen['release_at']) == 1 and in_bay(seen['release_at'][0], 0.30)   # let go once, in the bay

def test_camera_misjudging_a_half_hidden_caged_sphere_does_not_make_it_let_go():
    # the wings hide part of the big sphere from the camera: it looks smaller, so "further away"
    arena = Arena(objects={'large_sphere': (0, 0)})
    arena.pose = [1.5, 0.3, 0.0]
    arena.caged, arena.cage_state = 'large_sphere', 'CAGED_LARGE | done'
    ctl = DeliverController('large_sphere', Bay.from_world(**BAY))

    def bogus_far_sighting(a, c, t):
        if c.state in ('STAGE', 'ENTER'):
            c.observe(tuple(a.pose), (1.3, 0.1), t)            # "it's 1.3 m away" - but the LiDAR sees it in the V
    run(ctl, arena, 300, event=bogus_far_sighting)
    assert ctl.state == DONE and not ctl.lost, ctl.message
    assert in_bay(arena.obj['large_sphere'], 0.30)


def test_tilt_angle_from_the_imu():
    assert tilt_angle(0, 0, 0, 1) == pytest.approx(0.0)                       # upright
    assert tilt_angle(0, 0, math.sin(1.0), math.cos(1.0)) == pytest.approx(0.0, abs=1e-9)   # turned, upright
    roll = math.radians(20)
    assert tilt_angle(math.sin(roll / 2), 0, 0, math.cos(roll / 2)) == pytest.approx(roll)
    assert tilt_angle(math.sin(roll / 2), 0, 0, math.cos(roll / 2)) > TILT_LIMIT


def test_unknown_target_is_rejected():
    with pytest.raises(ValueError):
        FetchController('banana')


def test_lidar_cannot_turn_the_bay_away_from_the_map():
    """Many wall sightings that all look a bit turned (e.g. the big sphere parked in the bay skews the fit)
    may only turn the bay by Bay.WALL_TURN in total, never walk it round step by step."""
    from bay_pusher.autopilot import Bay
    bay = Bay((2.0, 0.0), 0.0)
    true_yaw = 0.25                                    # walls that look 0.25 rad turned, every time
    c, s = math.cos(true_yaw), math.sin(true_yaw)
    walls = []
    for k in range(131):                               # bay frame: two side walls and the back wall
        a = k * Bay.WALL_LEN / 130
        walls += [(a, Bay.SIDE_Y), (a, -Bay.SIDE_Y)]
    for k in range(111):
        walls.append((Bay.BACK_X, -Bay.SIDE_Y + k * 2 * Bay.SIDE_Y / 110))
    pts = [(2.0 + a * c - y * s, a * s + y * c) for a, y in walls]       # turned about the opening; robot at 0,0
    for _ in range(30):
        bay.observe_walls((0.0, 0.0, 0.0), pts)
    turned = abs(bay.heading - bay.map_heading)
    assert 0.03 < turned <= 0.06 + 1e-9          # follows the walls a little (~3 deg), no further


def test_stall_rescue_with_cargo_only_reverses():
    from bay_pusher.autopilot import GoTo
    """Jammed while carrying: the wiggle-free moves are reverses only (forward arcs / spins shook it loose)."""
    g = GoTo((3.0, 0.0), carry_x=SEAT_X['large_sphere'])
    pose, outs = (0.0, 0.0, 0.0), []
    for k in range(400):                     # told to drive, never moves: a pillar holds it
        lin, ang, _ = g.step(pose, k * 0.1, points=[(0.9, 0.2)])
        if g._escape is not None:            # a rescue move (not ordinary steering)
            outs.append((lin, ang))
    assert g.stalls >= 2 and outs
    assert all(lin < 0 for lin, _ in outs)   # only backwards: no forward arcs, no spins on the spot


def test_delivery_is_recorded_before_the_tidy_up_so_a_new_command_does_not_lose_it():
    """Video: "4" pressed while the wings were still folding after a delivery replaced the job before it
    finished, the delivery was never recorded, and "all three" went back into the bay for the big sphere."""
    arena = Arena(objects={'small_sphere': (1.747, 0.3)})
    arena.pose = [1.5, 0.3, 0.0]
    arena.caged, arena.cage_state = 'small_sphere', 'CAGED_SMALL | done'
    bay = Bay.from_world(**BAY)
    ctl = DeliverController('small_sphere', bay)

    class Interrupted(Exception):
        pass

    def interrupt(arena, ctl, t):
        if ctl.state == 'TUCK':
            raise Interrupted          # a new command arrives during the tidy-up
    with pytest.raises(Interrupted):
        run(ctl, arena, 200, event=interrupt)
    assert bay.contents == ['small_sphere']


def test_big_sphere_not_seen_in_the_bay_is_not_recorded_as_delivered():
    """It fell out unseen: recording it anyway made every later "deliver the big sphere" refuse."""
    arena = Arena(objects={'large_sphere': (0, 0)})
    arena.pose = [1.5, 0.3, 0.0]
    arena.caged, arena.cage_state = 'large_sphere', 'CAGED_LARGE | done'
    bay = Bay.from_world(**BAY)
    ctl = DeliverController('large_sphere', bay)

    def vanish(a, c, t):
        if c.state in ('EXIT', 'CHECK'):
            a.obj['large_sphere'] = (-20.0, -20.0)          # rolled away, out of the camera's view
    run(ctl, arena, 300, event=vanish)
    assert 'large_sphere' not in bay.contents
    assert bay.parking_problem('large_sphere') is None      # so it can be asked for again


def test_seen_in_the_bay_it_is_recorded():
    arena = Arena(objects={'large_sphere': (0, 0)})
    arena.pose = [1.5, 0.3, 0.0]
    arena.caged, arena.cage_state = 'large_sphere', 'CAGED_LARGE | done'
    bay = Bay.from_world(**BAY)
    run(DeliverController('large_sphere', bay), arena, 300)
    assert bay.contents == ['large_sphere']


def test_a_delivered_object_seen_outside_in_front_of_the_bay_is_forgotten():
    bay = Bay.from_world(**BAY)
    bay.contents = ['large_sphere']
    assert not bay.outside_after_all('large_sphere', bay.point(0.6))       # inside: still delivered
    assert not bay.outside_after_all('large_sphere', bay.point(2.0))       # "beyond the back wall": a
    assert bay.contents == ['large_sphere']                                # half-hidden sphere, keep it
    assert bay.outside_after_all('large_sphere', bay.point(-1.0))          # in front of the opening
    assert bay.contents == []


def test_carrying_the_big_sphere_turns_gently_but_drives_at_full_speed():
    from bay_pusher.autopilot import GoTo, BIG_CARRY_TURN, BIG_CARRY_ALPHA
    g = GoTo((0.0, 3.0), carry_x=SEAT_X['large_sphere'], max_speed=0.30, max_turn=0.9)   # goal 90 deg left
    prev, t = 0.0, 0.0
    for k in range(30):
        _, ang, _ = g.step((0.0, 0.0, 0.0), k * 0.1)
        assert abs(ang) <= BIG_CARRY_TURN + 1e-9
        assert abs(ang - prev) <= BIG_CARRY_ALPHA * 0.1 + 1e-9         # no sudden start of a turn
        prev = ang
    straight = GoTo((3.0, 0.0), carry_x=SEAT_X['large_sphere'], max_speed=0.30)
    lin = max(straight.step((0.0, 0.0, 0.0), k * 0.1)[0] for k in range(20))
    assert lin == pytest.approx(0.30, abs=0.01)                          # straight: full carrying speed
    small = GoTo((0.0, 3.0), carry_x=SEAT_X['small_sphere'], max_turn=0.9)
    assert max(abs(small.step((0.0, 0.0, 0.0), k * 0.1)[1]) for k in range(5)) > 0.5   # others unchanged


def test_caged_big_sphere_only_counts_as_lost_when_lidar_and_camera_both_lose_it():
    """Video: LiDAR said NOT SEEN with the sphere in the closed ring -> the robot opened the cage itself."""
    from bay_pusher.autopilot import cargo_status
    assert cargo_status('large_sphere', [], camera_sees=['large_sphere']) == 'OK (camera)'
    assert cargo_status('large_sphere', [], camera_sees=[]) == 'NOT SEEN'
    assert cargo_status('cylinder', [], camera_sees=['cylinder']) == 'OK (camera)'
    assert cargo_status('small_sphere', [], camera_sees=['small_sphere']) == 'OK'


def test_lidar_dropout_with_the_camera_still_seeing_it_does_not_drop_the_big_sphere():
    arena = Arena(objects={'large_sphere': (1.747, 0.3)})
    arena.pose = [1.5, 0.3, 0.0]
    arena.caged, arena.cage_state = 'large_sphere', 'CAGED_LARGE | done'
    bay = Bay.from_world(**BAY)
    ctl = DeliverController('large_sphere', bay)
    for k in range(80):                                  # 8 s of "LiDAR lost it, camera sees it"
        ctl.step(tuple(arena.pose), k * 0.1, cage_state=arena.cage_state, points=[],
                 cargo='OK' if k < 5 else 'OK (camera)')
    assert ctl.state != FAILED and not ctl.lost
