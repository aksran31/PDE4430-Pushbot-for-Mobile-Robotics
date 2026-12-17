"""autopilot.py - the robot's autonomous behaviours (pure Python: no ROS, unit-tested in a simulated arena).

Small state machines, each with ``step()`` returning (linear m/s, angular rad/s, cage command or None):

FetchController   find one object (spin, then move to look-out points), drive up to it round obstacles,
                  seat it in the V and close the web cage round it
DeliverController carry the caged object to the bay, park it, release it, back out and tuck the cage;
                  watches the cargo and gives up at once if the object is lost on the way
CageReset         lift the net and pull the boom in (before going back for a lost object)
GoPlace           just drive somewhere (home, or the bay entrance)
Mission           fetch + deliver for one object or all three; a lost object is fetched again (twice at most),
                  an object that cannot be found is skipped and reported

Frames: everything is in the MAP frame - SLAM (slam_toolbox) corrects wheel-odometry drift against the walls.
If SLAM is not running, the node falls back to the odom frame; both start at the start pad.
  * Object sightings arrive in the robot frame and are converted with the current pose, so the robot still
    knows where an object is after it drops out of the bottom of the camera image.
  * The bay comes from the static map in config/params.yaml and is corrected by the LiDAR (the shape of its
    three walls is matched against the scan) and by the camera (the yellow strip) - within limits, so it
    stays anchored to the map.  Before letting go of an object the robot checks it has a bay wall on both
    sides: it never releases an object outside the bay.
"""
import math

import numpy as np

from bay_pusher import cage_geometry as geo

SEAT_X = {'large_sphere': geo.seat_x(geo.LARGE_RADIUS), 'small_sphere': geo.seat_x(geo.SMALL_RADIUS),
          'cylinder': geo.seat_x(geo.SMALL_RADIUS)}
RADIUS = {'large_sphere': geo.LARGE_RADIUS, 'small_sphere': geo.SMALL_RADIUS, 'cylinder': geo.SMALL_RADIUS}
CAGE_CMD = {'large_sphere': 'cage_large', 'small_sphere': 'cage_small', 'cylinder': 'cage_small'}
LIDAR_SEES = ('large_sphere', 'cylinder')     # tall enough to cut the LiDAR's scan plane (0.37 m)
LIDAR_X = -0.08                                   # LiDAR position on the robot (x, robot frame)
SLICE_R = {'large_sphere': 0.29, 'cylinder': 0.10}   # their radius in the scan plane

DONE, FAILED = 'DONE', 'FAILED'


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def to_map(pose, rel):
    """Robot-frame point -> map frame, robot at pose (x, y, yaw)."""
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return x + c * rel[0] - s * rel[1], y + s * rel[0] + c * rel[1]


to_odom = to_map          # older name


def to_robot(pose, p):
    """Map-frame point -> robot frame."""
    x, y, yaw = pose
    dx, dy = p[0] - x, p[1] - y
    c, s = math.cos(yaw), math.sin(yaw)
    return c * dx + s * dy, -s * dx + c * dy


# ===================================================================== autopilot speed gear
# The console's + / - keys set it.  It scales only what the robot does with an EMPTY cage (searching, driving
# to an object, going home / to the bay, backing out).  The last 0.35 m to an object and carrying stay slow
# whatever the gear: faster there knocked the spheres away or let them slip out (v7b).
AUTO_GEARS = {'slow': 0.6, 'normal': 1.0, 'fast': 1.4}
MAX_LIN, MAX_TURN = 0.5, 1.4                       # the wheel controller's limits (controllers.yaml)
_gear = {'scale': 1.0}


def set_gear(name):
    """Set the autopilot speed gear ('slow' / 'normal' / 'fast'); returns the scale now in use."""
    _gear['scale'] = AUTO_GEARS.get(name, _gear['scale'])
    return _gear['scale']


def empty_speed(v):
    """A cruising speed with an empty cage, in the current gear (capped at the controller's limit)."""
    return min(v * _gear['scale'], MAX_LIN)


def empty_turn(w):
    return min(w * _gear['scale'], MAX_TURN)


def tilt_angle(qx, qy, qz, qw):
    """How far the robot leans from upright (rad), from its orientation quaternion: angle between its z
    axis and vertical.  Used by the tilt guard."""
    up_z = 1.0 - 2.0 * (qx * qx + qy * qy)        # z component of the robot's own z axis
    return math.acos(clamp(up_z, -1.0, 1.0))


TILT_LIMIT = math.radians(15)                     # past this (for 0.5 s) the robot is tipping: stop


def world_to_map(start_pose_world, p):
    """A point from the world map (assessment_bay README) -> map frame (origin = start pad, x = facing)."""
    sx, sy, syaw = start_pose_world
    c, s = math.cos(-syaw), math.sin(-syaw)
    dx, dy = p[0] - sx, p[1] - sy
    return c * dx - s * dy, s * dx + c * dy


# ===================================================================== LiDAR helpers
def lidar_near_seat(target, points, band=0.06):
    """How many LiDAR points lie on the near face of ``target`` as if it sat in the V."""
    if target not in LIDAR_SEES:
        return 0
    near = SEAT_X[target] - SLICE_R[target]           # x of the object's face closest to the LiDAR
    half = 0.6 * SLICE_R[target]
    return sum(1 for px, py in points or () if near - 0.03 <= px <= near + band and abs(py) <= half)


def seated_by_lidar(target, points):
    """True when the LiDAR sees the big sphere / cylinder right in the V (no need to drive any further)."""
    return lidar_near_seat(target, points) >= 3


def cargo_present(target, points, camera_sees=()):
    """Is the caged object still there?  LiDAR for the tall ones, camera for the small sphere."""
    if target in LIDAR_SEES and lidar_near_seat(target, points, band=0.10) >= 3:
        return True
    return target in camera_sees


# ===================================================================== clicks in RViz
def pick_clicked_object(click, known, max_dist=0.5):
    """Which remembered object did the user click on?  ``known`` = {name: (x, y)} (same frame as ``click``).
    Returns the nearest name within ``max_dist`` of the click, or None (= a click on the floor)."""
    best = None
    for name, p in known.items():
        d = math.hypot(click[0] - p[0], click[1] - p[1])
        if d <= max_dist and (best is None or d < best[0]):
            best = (d, name)
    return None if best is None else best[1]


def standoff(pose, target, dist):
    """A point ``dist`` short of ``target`` on the line from the robot (somewhere to look at it from)."""
    dx, dy = target[0] - pose[0], target[1] - pose[1]
    d = math.hypot(dx, dy)
    if d <= dist:
        return pose[0], pose[1]
    k = (d - dist) / d
    return pose[0] + dx * k, pose[1] + dy * k


# ===================================================================== objects against a wall
WALL_GAP = 0.20      # less floor than this behind the object (along the approach): no room to drop the net
WALL_CLEAR = 0.27    # robot centre at least this far from the wall when it drives along it
LINEUP_BACK = 0.80   # line up this far before the object
PICKUP_BACK = 1.00   # big sphere: line up this far behind it (room to drive round it without brushing it)
LINEUP_GIVE_UP = 30.0   # s (simulated) to reach the line-up point, else come in directly


def wall_behind(obj, r, points):
    """Is there a wall (or pillar) just beyond the object, where the net has to land?

    ``obj`` is the object's centre in the robot frame, ``r`` its radius.  LiDAR points on the far side of the
    object, within 0.4 m of its surface (for the big sphere that still reaches past the shadow it casts) must lie
    on a straight line to count as a wall; points spread out both ways mean a corner.  Returns None if there is enough floor, else a dict in the ROBOT frame:
    m (a point on the wall), d (wall direction), n (normal from the wall towards the object),
    w (object centre -> wall distance), gap (floor between object and wall along the approach).
    """
    ox, oy = obj
    rng = math.hypot(ox, oy)
    if rng < 1e-6:
        return None
    u = (ox / rng, oy / rng)
    pts = []
    for px, py in points or ():
        qx, qy = px - ox, py - oy
        dist = math.hypot(qx, qy)
        # only what is right behind the object counts: beyond its far side, within 0.4 m of its surface
        if qx * u[0] + qy * u[1] > 0.0 and r + 0.03 < dist < r + 0.40:
            pts.append((px, py))
    if len(pts) < 5:
        return None
    arr = np.asarray(pts)
    m = arr.mean(axis=0)
    vals, vecs = np.linalg.eigh(np.cov((arr - m).T))
    minor = math.sqrt(max(vals[0], 0.0))
    d = vecs[:, 1]                                        # direction of most spread = along the wall
    along = (arr - m) @ d
    if minor > 0.06:
        return dict(corner=True)                          # spread out both ways: two walls meeting
    if minor > 0.025 or along.max() - along.min() < 0.25:
        return None                                       # not a straight wall (a pillar, scattered points)
    n = np.array([-d[1], d[0]])
    if np.dot(np.array(obj) - m, n) < 0:
        n = -n
    w = float(np.dot(np.array(obj) - m, n))
    facing = -(u[0] * n[0] + u[1] * n[1])                 # 1 = we drive straight at the wall
    if facing < 0.2:
        return None
    gap = w / facing - r
    if gap >= WALL_GAP:
        return None
    return dict(m=(float(m[0]), float(m[1])), d=(float(d[0]), float(d[1])), n=(float(n[0]), float(n[1])),
                w=w, gap=gap)


def wall_lane(obj, r, wall, points, seat_x):
    """Pick a direction to drive ALONG the wall into the object (robot frame), or None if both are blocked
    (= it is in a corner).  Returns (D, offset): D = unit driving direction, offset = how far from the
    object's line (towards the open side) the robot's centre line runs."""
    ox, oy = obj
    n, w = wall['n'], wall['w']
    offset = max(0.0, WALL_CLEAR - w)
    best = None
    for sign in (1.0, -1.0):
        D = (sign * wall['d'][0], sign * wall['d'][1])
        ok = True
        for px, py in points or ():
            qx, qy = px - ox, py - oy
            if math.hypot(qx, qy) < r + 0.04:             # the object itself
                continue
            t, sd = qx * D[0] + qy * D[1], qx * n[0] + qy * n[1]
            if sd < -w + 0.05:                            # the wall itself
                continue
            beyond = r + 0.02 < t < r + 0.45 and sd < 0.40                       # where the net lands
            path = -(LINEUP_BACK + 0.35) < t < -(r + 0.02) and sd < offset + 0.32   # where the robot drives
            if beyond or path:
                ok = False
                break
        if ok:
            lx = ox - D[0] * LINEUP_BACK + n[0] * offset
            ly = oy - D[1] * LINEUP_BACK + n[1] * offset
            dist = math.hypot(lx, ly)
            if best is None or dist < best[0]:
                best = (dist, D, offset)
    return None if best is None else (best[1], best[2])


def lidar_vetoes(target, cargo):
    """For the big sphere / cylinder the LiDAR's cargo check ("OK" = it sees the object in the V) overrules a
    camera sighting that says it is lying somewhere else: with the side wings closed the camera sees only part
    of the big sphere, judges it smaller - so further away - and v8 let go of a sphere that was still caged."""
    return target in LIDAR_SEES and cargo.startswith('OK')


def avoid(points, ignore=None, carry_x=0.0, look=0.9, half_width=0.42, stop_gap=0.15):
    """Reactive avoidance from LiDAR points (robot frame).

    Returns (turn correction rad/s, speed scale 0..1, blocked?).
    ``ignore``  - an (x, y, radius) circle in the robot frame to leave out (the object we are going for);
                  a generous margin, because a camera range estimate is never perfect
    ``carry_x`` - x of the net when an object is caged: the object and the net show up in the scan
                  straight ahead, so points inside that box are left out, and the robot's "front" is the net.
    The closest point on each side counts (not the number of LiDAR hits); a point closer than ``stop_gap``
    in front of us means "blocked".
    """
    left = right = 0.0
    scale, blocked = 1.0, False
    front = max(geo.CR_LX, carry_x) + 0.03
    for px, py in points or ():
        if px <= 0.0 or px > front + look or abs(py) > half_width:
            continue
        if carry_x and px < carry_x + 0.08 and abs(py) < 0.36:
            continue
        if ignore and math.hypot(px - ignore[0], py - ignore[1]) < ignore[2] + 0.30:
            continue
        gap = px - front
        if gap < stop_gap and abs(py) < 0.30:
            blocked = True
        w = clamp(1.0 - max(gap, 0.0) / look, 0.0, 1.0)
        if py >= 0:
            left = max(left, w)
        else:
            right = max(right, w)
        scale = min(scale, clamp(gap / look, 0.25, 1.0))
    turn = 0.9 * (right * right - left * left)
    if blocked and abs(turn) < 0.2:
        turn = 0.5 if right >= left else -0.5
    return clamp(turn, -0.6, 0.6), scale, blocked


def turn_blocked(points, carry_x, turn, margin=0.15):
    """Would turning on the spot by ``turn`` rad (+ = left) swing the cage into something?

    Only the sector the cage sweeps through counts (plus the cage's own width), so a wall BESIDE the robot
    does not stop a turn away from it.  (v6 counted everything within reach, so in a corner the robot backed
    up for ever.)"""
    reach = carry_x + margin
    half = math.atan2(0.36, carry_x)                      # the cage's half-width, as an angle
    sweep = abs(turn) + half
    for px, py in points or ():
        if 0.0 < px < carry_x + 0.08 and abs(py) < 0.36:
            continue                                      # the caged object / net
        rho = math.hypot(px, py)
        if rho >= reach or rho < 0.31:                    # out of reach / the robot body's own circle
            continue
        a = math.atan2(py, px) * (1.0 if turn >= 0 else -1.0)   # angle measured in the turn direction
        if a < -half:
            a += 2 * math.pi
        if a <= sweep:
            return True
    return False


def rear_blocked(points):
    """Something right behind the robot (no room to back up)?"""
    return any(-0.45 < px < -0.12 and abs(py) < 0.27 for px, py in points or ())


class Detour:
    """Get past an obstacle that blocks the way, without dithering.

    Pointing at the goal and avoiding the obstacle pull in opposite directions; done naively the robot
    turns towards the goal, sees the obstacle, turns away, and repeats for ever.  So once blocked it
    COMMITS: picks the freer side once, turns until the corridor ahead is clear (plus a margin), then
    drives 0.5 m that way before heading for the goal again.
    """

    def __init__(self, carry_x=0.0, ignore=None):
        self.carry_x, self.ignore = carry_x, ignore
        self.active, self.phase = False, None
        self._dir, self._clear_yaw, self._mark = 1.0, None, None

    def start(self, pose, turn_hint):
        self.active, self.phase = True, 'turn'
        self._dir = 1.0 if turn_hint >= 0 else -1.0
        self._clear_yaw, self._mark = None, None

    def step(self, pose, points):
        x, y, yaw = pose
        turn, scale, blocked = avoid(points, ignore=self.ignore, carry_x=self.carry_x, look=0.6)
        if self.phase == 'turn':
            if not blocked and abs(turn) < 0.25:
                if self._clear_yaw is None:
                    self._clear_yaw = yaw
                elif abs(wrap(yaw - self._clear_yaw)) > 0.25:      # ~15 deg past "just clear"
                    self.phase, self._mark = 'drive', (x, y)
            return 0.0, 0.5 * self._dir
        if blocked:
            self.phase, self._clear_yaw = 'turn', None
            return 0.0, 0.5 * self._dir
        if math.hypot(x - self._mark[0], y - self._mark[1]) > 0.5:
            self.active = False
        return 0.22 * scale, clamp(turn, -0.4, 0.4)


class GoTo:
    """Drive to a map-frame point, round obstacles, then face ``heading`` (or None)."""

    STALL_TIME = 3.0           # told to move but not moving for this long -> wiggle free

    def __init__(self, goal, heading=None, tol=0.12, max_speed=0.45, max_turn=0.9, carry_x=0.0):
        self.goal, self.heading, self.tol = goal, heading, tol
        self.max_speed, self.max_turn, self.carry_x = max_speed, max_turn, carry_x
        self.state = 'DRIVE'
        self.detour = Detour(carry_x=carry_x)
        self._best, self._best_t = None, None
        self._turn_dir = None
        self._ref, self._escape, self.stalls = None, None, 0

    @property
    def escaping(self):
        return self._escape is not None

    @property
    def vmax(self):
        """Top speed: in the current gear with an empty cage, as given when carrying."""
        return self.max_speed if self.carry_x else empty_speed(self.max_speed)

    @property
    def wmax(self):
        return self.max_turn if self.carry_x else empty_turn(self.max_turn)

    def step(self, pose, now, points=()):
        """One control step, with a stall watchdog round it: if the wheels are told to move but the robot has
        not moved (3 cm) or turned (0.1 rad) for STALL_TIME, something is holding it (a wall behind it, the
        cage caught on a pillar) - then it tries, in turn, an arc backwards, an arc forwards and a turn, each
        for 1.5 s, away from the nearest obstacle."""
        x, y, yaw = pose
        if self._escape is not None:
            if now < self._escape[0]:
                return self._escape[1], self._escape[2], None
            self._escape, self._ref = None, None
        out = self._step(pose, now, points)
        if abs(out[0]) < 0.02 and abs(out[1]) < 0.05:
            self._ref = None
        elif self._ref is None or math.hypot(x - self._ref[1], y - self._ref[2]) > 0.03 or \
                abs(wrap(yaw - self._ref[3])) > 0.1:
            self._ref = (now, x, y, yaw)
        elif now - self._ref[0] > self.STALL_TIME:
            self.stalls += 1
            near = [(px, py) for px, py in points or () if not (0.0 < px < self.carry_x + 0.08 and abs(py) < 0.36)]
            away = -1.0 if near and min(near, key=lambda q: math.hypot(*q))[1] > 0 else 1.0
            lin, ang = [(-0.12, 0.4 * away), (0.10, 0.4 * away), (0.0, 0.5 * away)][(self.stalls - 1) % 3]
            self._escape, self._ref, self._turn_dir = (now + 1.5, lin, ang), None, None
            self.detour.active = False
            return lin, ang, None
        return out

    def _step(self, pose, now, points=()):
        x, y, yaw = pose
        rx, ry = to_robot(pose, self.goal)
        dist, bearing = math.hypot(rx, ry), math.atan2(ry, rx)

        if self.state == 'DRIVE':
            if dist < self.tol:
                self.state = 'FACE' if self.heading is not None else 'DONE'
            else:
                if self.detour.active:
                    lin, ang = self.detour.step(pose, points)
                    return lin, clamp(ang, -self.wmax, self.wmax), None
                if self._best is None or dist < self._best - 0.10:     # progress watchdog
                    self._best, self._best_t = dist, now
                if abs(bearing) > 0.6:
                    # turn on the spot towards the goal - with something in the cage, only if the cage's sweep
                    # is clear: the short way, else the long way, else back up, else creep forward
                    self._best_t = now
                    if not self.carry_x:
                        return 0.0, (1 if bearing > 0 else -1) * min(empty_turn(0.8), self.wmax), None
                    return self._carry_turn(bearing, points)
                self._turn_dir = None
                turn_avoid, scale, blocked = avoid(points, carry_x=self.carry_x)
                if blocked or now - self._best_t > 12.0:
                    self._best_t = now
                    self.detour.start(pose, turn_avoid if blocked else -bearing)
                    return 0.0, 0.0, None
                lin = clamp(0.6 * dist, 0.08, self.vmax) * scale
                return lin, clamp(1.8 * bearing + turn_avoid, -self.wmax, self.wmax), None

        if self.state == 'FACE':
            err = wrap(self.heading - yaw)
            if abs(err) < 0.03:
                self.state = 'DONE'
            else:
                w = clamp(1.5 * err, -self.wmax, self.wmax) if abs(err) > 0.1 else math.copysign(0.08, err)
                return 0.0, w, None
        return 0.0, 0.0, None

    def _carry_turn(self, bearing, points):
        """Turn on the spot with an object in the cage, without swinging it into anything."""
        short = 1.0 if bearing > 0 else -1.0

        def left(d):                                   # angle still to turn in direction d
            return abs(bearing) if d == short else 2 * math.pi - abs(bearing)
        if self._turn_dir is not None and turn_blocked(points, self.carry_x, self._turn_dir * left(self._turn_dir)):
            self._turn_dir = None                      # something came into the way: plan again
        if self._turn_dir is None:
            for d in (short, -short):
                if not turn_blocked(points, self.carry_x, d * left(d)):
                    self._turn_dir = d
                    break
        if self._turn_dir is not None:
            return 0.0, self._turn_dir * min(0.6, self.wmax), None
        if not rear_blocked(points):
            return -0.12, 0.0, None
        if not avoid(points, carry_x=self.carry_x, look=0.4)[2]:
            return 0.08, 0.0, None
        return 0.0, short * 0.2, None                  # boxed in: turn slowly the short way (watchdog helps)

    @property
    def done(self):
        return self.state == 'DONE'


# ===================================================================== fetch
class FetchController:
    """Find ``target`` with the camera, drive up to it, seat it in the V and cage it.

    (hint)   started from a click in RViz: first drive to 0.9 m short of where it was last seen (ROAM)
    SEARCH   turn on the spot (one full turn) looking for it
    ROAM     not seen: drive to the nearest unvisited look-out point, then SEARCH again
    TURN     face the object
    APPROACH drive towards it, steering to keep it centred and round obstacles, slowing down near it
    COMMIT   last ~0.35 m on odometry (the object has dropped out of the image); stops early if the LiDAR
             already sees the big sphere / cylinder sitting in the V
    WALL_LINEUP  (object against a wall: no floor behind it for the net) go to a point beside the wall,
                 0.8 m before the object, facing ALONG the wall
    WALL_IN  drive along the wall into the object: the V pushes it off the wall towards the middle,
             and the net now drops on the clear floor further along the wall
    CAGE     close the web cage (stand still: the net goes out past the object, drops and pulls it in)
    VERIFY   1 s: if the camera sees it lying OUTSIDE the closed cage, UNCAGE (net up) and BACKOFF to re-aim
    BACKOFF  net BLOCKED, or the object is off-centre: reverse, then aim at it again with the camera (TURN)
             and come in again.  The net is never dropped on an object the camera sees off to one side:
             landing on its side is what tipped the robot over.
    """

    def __init__(self, target, lookouts=(), search_turn=0.7, max_speed=0.30, min_speed=0.06, commit_dist=0.35,
                 push_extra=0.04, creep=0.0, stale=1.0, timeout=300.0, hint=None, commit_speed=0.06,
                 approach_fn=None):
        if target not in SEAT_X:
            raise ValueError(f'unknown target {target}')
        self.target, self.lookouts = target, list(lookouts)
        self.p = dict(search_turn=search_turn, max_speed=max_speed, min_speed=min_speed,
                      commit_dist=commit_dist, push_extra=push_extra, creep=creep, stale=stale, timeout=timeout,
                      commit_speed=commit_speed)
        self.state, self.message = 'SEARCH', f'looking for the {target.replace("_", " ")}'
        self.est = None
        self.last_seen = self.start = None
        self._searched, self._last_yaw = 0.0, None
        self._roam = None
        self._mark, self._todo = None, 0.0
        self._cage_sent = self._retried = False
        self.detour = Detour()
        self._wall_checked, self._wall = False, None
        self.hint = hint
        self.approach_fn = approach_fn         # est -> heading to come in on (big sphere: the way it will be carried)
        self.approach_heading = None
        self._lineup_t, self._plan_est, self._replans = None, None, 0
        self._rel, self._rel_t = None, None     # latest camera sighting (robot frame), even close up
        self._t_caged, self._sent_release = None, False
        self._reaims = 0

    OFF_CENTRE = 0.08          # m: seen this far to one side close up -> do not drop the net, re-aim
    MAX_REAIMS = 3

    def observe(self, pose, rel_xy, now):
        """A camera sighting of the target at ``rel_xy`` (robot frame)."""
        self._rel, self._rel_t = rel_xy, now
        if self.state in ('COMMIT', 'CAGE', 'VERIFY', 'UNCAGE', 'BACKOFF', 'WALL_IN', DONE, FAILED):
            return
        p = to_map(pose, rel_xy)
        self.est = p if self.est is None else (0.6 * self.est[0] + 0.4 * p[0], 0.6 * self.est[1] + 0.4 * p[1])
        self.last_seen = now

    def step(self, pose, now, cage_state='', points=(), cargo=''):
        if self.start is None:
            self.start = now
        if self.state in (DONE, FAILED):
            return 0.0, 0.0, None
        if now - self.start > self.p['timeout']:
            return self._fail('timed out')
        p, (x, y, yaw) = self.p, pose
        seen = self.last_seen is not None and now - self.last_seen < p['stale']

        if self.hint is not None:                    # clicked in RViz: go and look where it was last seen
            self._roam = GoTo(standoff(pose, self.hint, 0.9))
            self.hint = None
            if not seen:
                self.state, self.message = 'ROAM', 'going to where it was last seen'

        if self.state in ('SEARCH', 'ROAM') and seen:
            self.state, self.message = 'TURN', 'found it: turning to face it'

        if self.state == 'SEARCH':
            if self._last_yaw is not None:
                self._searched += abs(wrap(yaw - self._last_yaw))
            self._last_yaw = yaw
            if self._searched < 2 * math.pi + 0.3:
                return 0.0, empty_turn(p['search_turn']), None
            if not self.lookouts:
                return self._fail(f'cannot find the {self.target.replace("_", " ")} anywhere')
            nxt = min(self.lookouts, key=lambda q: math.hypot(q[0] - x, q[1] - y))
            self.lookouts.remove(nxt)
            self._roam = GoTo(nxt)
            self.state, self.message = 'ROAM', 'not in sight: moving to look somewhere else'

        if self.state == 'ROAM':
            out = self._roam.step(pose, now, points)
            if not self._roam.done:
                return out
            self.state, self.message = 'SEARCH', f'looking for the {self.target.replace("_", " ")}'
            self._searched, self._last_yaw = 0.0, None
            return 0.0, 0.0, None

        rx, ry = to_robot(pose, self.est)
        rng, bearing = math.hypot(rx, ry), math.atan2(ry, rx)

        if self.detour.active:
            self.detour.ignore = (rx, ry, RADIUS[self.target])
            lin, ang = self.detour.step(pose, points)
            if not self.detour.active:
                self.state = 'TURN'
            return lin, ang, None

        if self.state == 'TURN':
            if abs(bearing) < 0.10:
                self.state, self.message = 'APPROACH', 'driving up to it'
            else:
                return 0.0, clamp(1.5 * bearing, -0.6, 0.6), None

        # big sphere: come in from a chosen direction (the way it will be carried), so that once it is caged
        # the robot can drive off STRAIGHT ahead - turning on the spot with it caged is what throws it out
        if self.approach_fn is not None and self._wall is None and self.state in ('TURN', 'APPROACH'):
            h = self.approach_fn(self.est, [to_map(pose, q) for q in points or ()])
            if h is None:                                 # no clear way to do it: come in directly
                self.approach_fn = None
                return 0.0, 0.0, None
            self.approach_heading = h
            D, N = (math.cos(h), math.sin(h)), (-math.sin(h), math.cos(h))
            self._wall = dict(D=D, N=N, offset=0.0, side=1.0, approach=True)
            self._wall_checked = True
            ex, ey = self.est
            # the goal is fixed here, NOT re-aimed at every new sighting: in Gazebo the robot brushes the sphere
            # going round it, the sphere shifts, and a goal that follows it keeps the robot circling (video)
            self._lineup = GoTo((ex - D[0] * PICKUP_BACK, ey - D[1] * PICKUP_BACK), heading=h, max_speed=0.3)
            self._lineup_t, self._plan_est, self._replans = now, (ex, ey), 0
            self.state, self.message = 'WALL_LINEUP', 'lining up behind it, facing the way it will be carried'
            return 0.0, 0.0, None

        if self.state == 'APPROACH' and not self._wall_checked and rng < 1.1:
            self._wall_checked = True
            r = SLICE_R.get(self.target, RADIUS[self.target])
            wall = wall_behind((rx, ry), r, points)
            if wall is not None and wall.get('corner'):
                return self._fail('it is jammed in a corner: no room for the net - nudge it out first')
            if wall is not None:
                lane = wall_lane((rx, ry), r, wall, points, SEAT_X[self.target])
                if lane is None:
                    return self._fail('it is jammed in a corner: no room for the net - nudge it out first')
                (dx, dy), offset = lane
                c, s = math.cos(yaw), math.sin(yaw)
                D = (c * dx - s * dy, s * dx + c * dy)                       # -> map frame
                N = (c * wall['n'][0] - s * wall['n'][1], s * wall['n'][0] + c * wall['n'][1])
                self._wall = dict(D=D, N=N, offset=offset, side=1.0 if D[0] * N[1] - D[1] * N[0] > 0 else -1.0)
                ex, ey = self.est
                goal = (ex - D[0] * LINEUP_BACK + N[0] * (offset + 0.08),
                        ey - D[1] * LINEUP_BACK + N[1] * (offset + 0.08))
                self._lineup = GoTo(goal, heading=math.atan2(D[1], D[0]), max_speed=0.2)
                self.state, self.message = 'WALL_LINEUP', 'it is against a wall: lining up to come in along the wall'
                return 0.0, 0.0, None

        if self.state == 'WALL_LINEUP':
            if self._wall.get('approach'):
                if now - self._lineup_t > LINEUP_GIVE_UP:  # can't get there (a pillar, it moved): come in directly
                    self.approach_fn, self._wall = None, None
                    self.state, self.message = 'TURN', 'cannot line up behind it: coming in directly'
                    return 0.0, 0.0, None
            out = self._lineup.step(pose, now, points)
            if not self._lineup.done:
                return out
            if self._wall.get('approach') and self._replans < 2 and \
                    math.hypot(self.est[0] - self._plan_est[0], self.est[1] - self._plan_est[1]) > 0.20:
                self._replan_lineup(now)                  # it was bumped while we went round: line up again
                return 0.0, 0.0, None
            self.state, self.message = 'WALL_IN', 'driving along the wall into it'

        if self.state == 'WALL_IN':
            D, N = self._wall['D'], self._wall['N']
            qx, qy = x - self.est[0], y - self.est[1]
            t, sd = qx * D[0] + qy * D[1], qx * N[0] + qy * N[1]
            if seated_by_lidar(self.target, points) or t >= -SEAT_X[self.target] + p['push_extra']:
                if self._wall.get('approach'):
                    return self._start_cage('lined up and seated: closing the web cage', now, pose)
                return self._start_cage('pushed it off the wall into the V: closing the web cage')   # off-centre on purpose
            want = math.atan2(D[1], D[0]) + self._wall['side'] * clamp(1.5 * (self._wall['offset'] - sd), -0.3, 0.3)
            return 0.08, clamp(2.0 * wrap(want - yaw), -0.4, 0.4), None

        if self.state == 'APPROACH':
            to_go = rng - SEAT_X[self.target]
            if seated_by_lidar(self.target, points):
                return self._start_cage('the LiDAR sees it in the V: closing the web cage', now, pose)
            if abs(bearing) > 0.35:
                self.state, self.message = 'TURN', 'turning to face it again'
                return 0.0, 0.0, None
            if to_go < p['commit_dist']:
                self.state, self.message = 'COMMIT', 'last stretch: seating it in the V'
                self._mark, self._todo = (x, y), max(to_go, 0.0) + p['push_extra']
            else:
                turn_avoid, scale, blocked = avoid(points, ignore=(rx, ry, RADIUS[self.target]))
                if blocked:
                    self.message = 'obstacle in the way: going round it'
                    self.detour.ignore = (rx, ry, RADIUS[self.target])
                    self.detour.start(pose, turn_avoid)
                    return 0.0, 0.0, None
                lin = clamp(0.5 * to_go, p['min_speed'], empty_speed(p['max_speed'])) * scale   # slows near it
                return lin, clamp(1.5 * bearing + turn_avoid, -0.5, 0.5), None

        if self.state == 'COMMIT':
            if seated_by_lidar(self.target, points) or math.hypot(x - self._mark[0], y - self._mark[1]) >= self._todo:
                return self._start_cage('seated: closing the web cage', now, pose)
            return p['commit_speed'], clamp(bearing, -0.2, 0.2), None

        if self.state == 'CAGE':
            if not self._cage_sent:
                self._cage_sent = True
                return p['creep'], 0.0, CAGE_CMD[self.target]
            if cage_state.startswith('CAGED'):
                self.state, self.message, self._t_caged = 'VERIFY', 'caged: checking it is really inside', now
                return 0.0, 0.0, None
            if cage_state.startswith('BLOCKED') or cage_state.startswith('STUCK'):
                if self._retried:
                    return self._fail('the net could not close twice - check the object is in the V')
                self._retried = True
                self.state, self.message = 'BACKOFF', 'net blocked: backing off to aim again'
                self._mark, self._todo = (x, y), 0.30
                return 0.0, 0.0, None
            return p['creep'], 0.0, None

        if self.state == 'VERIFY':
            # the camera seeing it OUTSIDE the closed cage = the net closed on nothing: lift it and go again
            # (positive evidence only - not seeing it proves nothing)
            fresh = self._rel is not None and self._rel_t >= self._t_caged and not lidar_vetoes(self.target, cargo)
            if fresh and math.hypot(self._rel[0] - SEAT_X[self.target], self._rel[1]) > 0.35:
                self._reaims += 1
                if self._reaims > self.MAX_REAIMS:
                    return self._fail('the cage keeps closing without it inside')
                self.state, self.message, self._sent_release = 'UNCAGE', 'the cage closed on nothing: lifting it', False
                return 0.0, 0.0, None
            if now - self._t_caged > 1.0:
                self.state, self.message = DONE, 'caged'
            return 0.0, 0.0, None

        if self.state == 'UNCAGE':
            if not self._sent_release:
                self._sent_release = True
                return 0.0, 0.0, 'release'
            if cage_state.startswith('OPEN'):
                self.state, self.message = 'BACKOFF', 'backing off to aim again'
                self._mark, self._todo = (x, y), 0.30
            return 0.0, 0.0, None

        if self.state == 'BACKOFF':
            if math.hypot(x - self._mark[0], y - self._mark[1]) >= self._todo:
                self._wall_checked = True                 # keep the plan we had (along the wall or not)
                if self._wall is not None and self._wall.get('approach'):
                    self._replan_lineup(now)
                elif self._wall is not None:
                    self._lineup = GoTo(self._lineup.goal, heading=self._lineup.heading, max_speed=0.2)
                    self.state, self.message = 'WALL_LINEUP', 'lining up along the wall again'
                else:
                    self.state, self.message = 'TURN', 'aiming at it again'
                return 0.0, 0.0, None
            return -p['min_speed'], 0.0, None
        return 0.0, 0.0, None

    def _replan_lineup(self, now):
        """Line up behind the object again, from where the camera sees it NOW (same heading)."""
        D = self._wall['D']
        ex, ey = self.est
        self._lineup = GoTo((ex - D[0] * PICKUP_BACK, ey - D[1] * PICKUP_BACK), heading=self.approach_heading,
                            max_speed=0.3)
        self._lineup_t, self._plan_est = now, (ex, ey)
        self._replans += 1
        self.state, self.message = 'WALL_LINEUP', 'it moved: lining up behind it again'

    def _start_cage(self, why, now=None, pose=None):
        # last look before dropping the net: if the camera sees it off to one side, back off and re-aim instead
        fresh = self._rel is not None and now is not None and now - self._rel_t < 0.5
        if fresh and abs(self._rel[1]) > self.OFF_CENTRE and self._rel[0] < 1.2:
            self._reaims += 1
            if self._reaims > self.MAX_REAIMS:
                return self._fail('it keeps ending up off to one side of the V - not dropping the net on it')
            self.state = 'BACKOFF'
            self.message = f'it is {100 * abs(self._rel[1]):.0f} cm off-centre: backing off to aim again'
            self._mark, self._todo = (pose[0], pose[1]), 0.30
            return 0.0, 0.0, None
        self.state, self.message, self._cage_sent = 'CAGE', why, False
        return 0.0, 0.0, None

    def _fail(self, why):
        self.state, self.message = FAILED, why
        return 0.0, 0.0, None


# ===================================================================== the bay
class Bay:
    """The loading bay in the map frame: opening centre, and the heading that points INTO the bay."""

    MAX_SHIFT = 0.25                     # the camera may move the map's bay position by this much at most

    def __init__(self, opening, heading, inner_width=1.0, inner_depth=1.2, strip_half=0.05):
        self.map_opening = tuple(opening)        # from the map: the anchor
        self.map_heading = heading               # ... and its direction (the LiDAR may only tweak it a little)
        self.opening, self.heading = tuple(opening), heading
        self.inner_width, self.inner_depth, self.strip_half = inner_width, inner_depth, strip_half
        self.contents = []

    @classmethod
    def from_world(cls, start_pose_world, opening_world, into_bay_heading_world, **kw):
        """Convert the map (world frame) into the robot's map frame, given where the robot started."""
        return cls(world_to_map(start_pose_world, opening_world),
                   wrap(into_bay_heading_world - start_pose_world[2]), **kw)

    def point(self, along, across=0.0):
        """A point ``along`` metres into the bay from the opening (negative = in front of it)."""
        c, s = math.cos(self.heading), math.sin(self.heading)
        return self.opening[0] + along * c - across * s, self.opening[1] + along * s + across * c

    def observe_strip(self, pose, rel_xy, weight=0.2):
        """The camera saw the WHOLE yellow strip at ``rel_xy`` (robot frame): nudge the opening towards it.

        Anchored to the map: a sighting further than MAX_SHIFT from the MAP position is ignored, and the
        estimate can never move further than MAX_SHIFT from it.  (Version 3 compared each sighting with the
        already-nudged estimate, so a biased sighting could walk the bay away step by step.)
        """
        p = to_map(pose, rel_xy)
        mx, my = self.map_opening
        if math.hypot(p[0] - mx, p[1] - my) > self.MAX_SHIFT:
            return False
        nx = (1 - weight) * self.opening[0] + weight * p[0]
        ny = (1 - weight) * self.opening[1] + weight * p[1]
        d = math.hypot(nx - mx, ny - my)
        if d > self.MAX_SHIFT:
            nx, ny = mx + (nx - mx) * self.MAX_SHIFT / d, my + (ny - my) * self.MAX_SHIFT / d
        self.opening = (nx, ny)
        return True

    # wall centre lines in the bay frame (along = into the bay from the opening, across = to the left)
    SIDE_Y, BACK_X, WALL_LEN = 0.55, 1.25, 1.30
    WALL_SHIFT = 0.40                    # the LiDAR may move the map's bay position by this much at most
    WALL_TURN = 0.06                     # ... and turn its direction by this much at most (rad, ~3.4 deg)

    def contains(self, p, margin=0.0):
        """Is map point ``p`` inside the bay (past the opening, between the walls)?"""
        along, across = self.to_bay([p])[0]
        return margin < along < self.BACK_X and abs(across) < self.SIDE_Y

    def to_bay(self, p):
        """Map-frame points (N x 2 array) -> bay frame (along, across)."""
        c, s = math.cos(self.heading), math.sin(self.heading)
        d = np.asarray(p, float) - np.array(self.opening)
        return np.stack([d[:, 0] * c + d[:, 1] * s, -d[:, 0] * s + d[:, 1] * c], axis=1)

    @classmethod
    def wall_distance(cls, a, c):
        """Distance from bay-frame points (arrays a = along, c = across) to the three wall centre lines."""
        side_a = np.clip(a, 0.0, cls.WALL_LEN)
        d_left = np.hypot(a - side_a, c - cls.SIDE_Y)
        d_right = np.hypot(a - side_a, c + cls.SIDE_Y)
        back_c = np.clip(c, -cls.SIDE_Y - 0.05, cls.SIDE_Y + 0.05)
        d_back = np.hypot(a - cls.BACK_X, c - back_c)
        return np.minimum(np.minimum(d_left, d_right), d_back)

    def observe_walls(self, pose, rel_points, carry_x=0.0):
        """Match the bay's three walls against the LiDAR scan and move the bay estimate onto them.

        Tries small shifts (+-0.4 m) and turns (+-0.08 rad) of the wall model and keeps the one that the most
        scan points lie on.  Returns True if the bay estimate was updated.
        """
        pts = [to_map(pose, q) for q in rel_points
               if not (carry_x and 0.0 < q[0] < carry_x + 0.08 and abs(q[1]) < 0.36)]
        if len(pts) < 30:
            return False
        b = self.to_bay(pts)
        keep = (b[:, 0] > -0.3) & (b[:, 0] < 1.7) & (np.abs(b[:, 1]) < 1.0)
        b = b[keep]
        if len(b) < 30:
            return False
        best = (-1, 0.0, 0.0, 0.0)
        for dyaw in (-0.08, -0.04, 0.0, 0.04, 0.08):
            cy, sy = math.cos(dyaw), math.sin(dyaw)
            ra, rc = b[:, 0] * cy + b[:, 1] * sy, -b[:, 0] * sy + b[:, 1] * cy
            for da in np.arange(-0.40, 0.401, 0.05):
                for dc in np.arange(-0.40, 0.401, 0.05):
                    score = int(np.count_nonzero(self.wall_distance(ra - da, rc - dc) < 0.07))
                    if score > best[0]:
                        best = (score, da, dc, dyaw)
        score, da, dc, dyaw = best
        if score < max(25, 0.5 * len(b)):
            return False                       # the walls are not (clearly) in view
        c, s = math.cos(self.heading), math.sin(self.heading)
        new = (self.opening[0] + da * c - dc * s, self.opening[1] + da * s + dc * c)
        mx, my = self.map_opening
        d = math.hypot(new[0] - mx, new[1] - my)
        if d > self.WALL_SHIFT:
            return False                       # too far from the map: not the bay
        self.opening = (0.5 * self.opening[0] + 0.5 * new[0], 0.5 * self.opening[1] + 0.5 * new[1])
        # the direction is anchored to the map too.  (v8 added each fit's small turn to the last one with no
        # limit: slightly lopsided Gazebo scans turned the bay round, a little every second, until the robot
        # drove to "the bay entrance" in the middle of the arena, or behind the bay's back wall.)
        turned = clamp(wrap(self.heading + 0.5 * dyaw - self.map_heading), -self.WALL_TURN, self.WALL_TURN)
        self.heading = wrap(self.map_heading + turned)
        return True

    def _scan_points(self, pose, rel_points, carry_x, max_range=4.0):
        return np.array([to_map(pose, q) for q in rel_points
                         if math.hypot(*q) < max_range and
                         not (carry_x and 0.0 < q[0] < carry_x + 0.08 and abs(q[1]) < 0.36)]).reshape(-1, 2)

    def walls_seen(self, pose, rel_points, carry_x=0.0, tol=0.08):
        """How many scan points lie on each of the three bay walls where we THINK the bay is: (left, right, back)."""
        pts = self._scan_points(pose, rel_points, carry_x)
        if len(pts) == 0:
            return 0, 0, 0
        b = self.to_bay(pts)
        a, c = b[:, 0], b[:, 1]
        on_side = (a > -0.05) & (a < self.WALL_LEN + 0.05)
        left = int(np.count_nonzero(on_side & (np.abs(c - self.SIDE_Y) < tol)))
        right = int(np.count_nonzero(on_side & (np.abs(c + self.SIDE_Y) < tol)))
        back = int(np.count_nonzero((np.abs(a - self.BACK_X) < tol) & (np.abs(c) < self.SIDE_Y + 0.05)))
        return left, right, back

    def find_globally(self, pose, rel_points, carry_x=0.0):
        """Look for the bay ANYWHERE in the scan (any position within 3.5 m, any direction) by its unique shape:
        two parallel walls 1.1 m apart joined by a back wall.  Used when the bay is not where the map says,
        i.e. the robot's own position estimate has gone wrong (SLAM lost track).  On a clear match the bay
        estimate - and its anchor - move there; the robot then works relative to what it SEES.
        Returns True if the bay was found."""
        pts = self._scan_points(pose, rel_points, carry_x)
        if len(pts) < 40:
            return False
        if len(pts) > 160:
            pts = pts[np.linspace(0, len(pts) - 1, 160).astype(int)]
        rx, ry = pose[0], pose[1]
        best = (0, None)
        for h in np.arange(-math.pi, math.pi, math.radians(5)):            # coarse: every 5 deg, 0.15 m
            u, v = np.array([math.cos(h), math.sin(h)]), np.array([-math.sin(h), math.cos(h)])
            pa, pc = pts @ u, pts @ v
            ra, rc = rx * u[0] + ry * u[1], rx * v[0] + ry * v[1]
            grid = np.arange(-3.5, 3.51, 0.15)
            oa, oc = (ra + grid)[:, None, None], (rc + grid)[None, :, None]
            d = self.wall_distance(pa[None, None, :] - oa, pc[None, None, :] - oc)
            score = np.count_nonzero(d < 0.10, axis=2)
            i, j = np.unravel_index(np.argmax(score), score.shape)
            if score[i, j] > best[0]:
                best = (int(score[i, j]), (h, float(oa[i, 0, 0]), float(oc[0, j, 0])))
        if best[1] is None:
            return False
        h0, oa0, oc0 = best[1]
        fine = (0, None)                                                     # refine: 1 deg, 0.03 m
        for h in h0 + np.radians(np.arange(-5, 5.1, 1.0)):
            u, v = np.array([math.cos(h), math.sin(h)]), np.array([-math.sin(h), math.cos(h)])
            pa, pc = pts @ u, pts @ v
            # the coarse opening (in the coarse frame) expressed in this frame
            ox = oa0 * math.cos(h0) - oc0 * math.sin(h0)
            oy = oa0 * math.sin(h0) + oc0 * math.cos(h0)
            g = np.arange(-0.18, 0.181, 0.03)
            oa = (ox * u[0] + oy * u[1] + g)[:, None, None]
            oc = (ox * v[0] + oy * v[1] + g)[None, :, None]
            d = self.wall_distance(pa[None, None, :] - oa, pc[None, None, :] - oc)
            score = np.count_nonzero(d < 0.06, axis=2)
            i, j = np.unravel_index(np.argmax(score), score.shape)
            if score[i, j] > fine[0]:
                a_, c_ = float(oa[i, 0, 0]), float(oc[0, j, 0])
                fine = (int(score[i, j]), (h, a_ * u[0] + c_ * v[0], a_ * u[1] + c_ * v[1]))
        if fine[1] is None:
            return False
        h, ox, oy = fine[1]
        trial = Bay((ox, oy), wrap(h), self.inner_width, self.inner_depth, self.strip_half)
        left, right, back = trial.walls_seen(pose, rel_points, carry_x, tol=0.06)
        if min(left, right, back) < 6 or left + right + back < 35:
            return False                                                     # not clearly the bay's U shape
        if sum(trial.walls_seen(pose, rel_points, carry_x)) < 1.5 * sum(self.walls_seen(pose, rel_points, carry_x)):
            return False                                                     # no better than what we had
        self.opening, self.heading = (ox, oy), wrap(h)
        self.map_opening, self.map_heading = (ox, oy), wrap(h)               # re-anchor to what the LiDAR sees
        return True

    def walls_both_sides(self, pose, rel_points, carry_x=0.0):
        """Does the LiDAR show a bay side wall on BOTH sides of the robot right now?  (Checked before release.)"""
        pts = [to_map(pose, q) for q in rel_points
               if not (carry_x and 0.0 < q[0] < carry_x + 0.08 and abs(q[1]) < 0.36)]
        if not pts:
            return False
        b = self.to_bay(pts)
        ra = self.to_bay([pose[:2]])[0, 0]
        near = (b[:, 0] > ra - 0.5) & (b[:, 0] < ra + 0.9)
        left = b[near & (b[:, 1] > 0.40) & (b[:, 1] < 0.72)]
        right = b[near & (b[:, 1] < -0.40) & (b[:, 1] > -0.72)]
        if len(left) < 8 or len(right) < 8:
            return False
        # each must look like a WALL (a line at least 0.4 m long), and the two must be the bay's width apart
        # (inner faces 1.0 m) - not the outside of one bay wall plus a stray pillar
        if np.ptp(left[:, 0]) < 0.4 or np.ptp(right[:, 0]) < 0.4:
            return False
        return bool(0.85 < np.median(left[:, 1]) - np.median(right[:, 1]) < 1.25)

    def slot(self, target):
        """Where (along, across) in the bay the CENTRE of ``target`` should end up.

        The bay (1.0 m x 1.2 m) holds all three only if they are parked sensibly, and nothing may have to be
        driven THROUGH an object that is already there:
          * large sphere first -> back centre; the small ones later go to the two FRONT corners.
          * small ones first   -> the two BACK corners; the large sphere later goes to the FRONT centre.
        """
        smalls_in = [n for n in self.contents if n != 'large_sphere']
        if target == 'large_sphere':
            return (0.45, 0.0) if smalls_in else (0.80, 0.0)
        along = 0.30 if 'large_sphere' in self.contents else 0.95
        across = 0.22 if len(smalls_in) % 2 == 0 else -0.22
        return along, across

    def parking_problem(self, target):
        """None if ``target`` can be parked, else why not."""
        smalls_in = [n for n in self.contents if n != 'large_sphere']
        if target in self.contents:
            return f'the {target.replace("_", " ")} is already in the bay'
        if target == 'large_sphere' and len(smalls_in) == 1:
            return ('one small object is in the bay: parking the big sphere now would block the other '
                    'corner - deliver the other small object first')
        if target != 'large_sphere' and 'large_sphere' in self.contents[1:]:
            return 'the big sphere is parked at the front of the bay: there is no way past it any more'
        return None


# ===================================================================== deliver / reset / go somewhere
class DeliverController:
    """Carry a caged ``target`` into ``bay``, release it, back out and tuck the cage.

    STAGE    drive (round obstacles) to a point in front of the opening, then face the bay
    ENTER    drive straight in, holding this object's parking lane
    (check)  before letting go: bay walls on BOTH sides in the LiDAR, else REALIGN (back out, line up again)
    RELEASE  lift the net
    EXIT     wait a second for it to settle, then reverse straight out
    CHECK    look back into the bay: the camera must see it INSIDE.  Seen outside (it rolled out) -> report it
             lost, so the mission goes back for it.  Not seen at all -> carry on (it may just be hidden).
    TUCK     boom in, ready for the next object
    While carrying, it NEVER lets go because a check merely fails to SEE the object (the camera can't see the
    small sphere behind the V cradle, and a LiDAR miss is not proof): only a camera sighting of the object lying
    AWAY from the cage (twice within 1.5 s) counts as "it fell out" -> stop and report it lost.
    """
    CHECK_TIME = 2.5
    STAGE_DIST = 1.3
    AWAY = 0.6                  # a sighting this far from where the caged object sits = it is not in the cage
    LIDAR_LOST = 2.0            # s: the LiDAR stopped seeing the big sphere / cylinder in the V this long = lost
    GATE_TOL = 0.10             # m: big sphere must be this close to the lane centre as it reaches the opening

    def __init__(self, target, bay, timeout=240.0, lined_up=False):
        self.target, self.bay, self.timeout = target, bay, timeout
        seat = SEAT_X[target]
        self.carry_x = geo.net_x('large' if target == 'large_sphere' else 'small')
        along, self.across = bay.slot(target)
        self.enter_to = along - seat
        # turn gently with the big sphere: it is heavy and sticks out in front
        self.goto = GoTo(bay.point(-self.STAGE_DIST, self.across), heading=bay.heading, carry_x=self.carry_x,
                         max_speed=0.30,
                         # big sphere lined up on the bay line (2nd leg): only small, slow corrections
                         max_turn=(0.2 if lined_up else 0.45) if target == 'large_sphere' else 0.7)
        self.state, self.message = 'STAGE', 'carrying it to the bay'
        self.start = None
        self.lost = False
        self._last_fit = -9.0
        self._realigns = 0
        self._away_at = None
        self._sent = False
        self._mark = None
        self._seen = None
        self._t = None
        self._cargo = ''
        self._lidar_saw_it, self._lidar_gone = False, None
        self._relocated, self._gate_tries = 0, 0

    def observe(self, pose, rel_xy, now):
        """A camera sighting of the target: while carrying, seen away from the cage = it fell out;
        after letting go, CHECK uses it to see whether it is really in the bay."""
        self._seen = (to_map(pose, rel_xy), now)
        if lidar_vetoes(self.target, self._cargo):
            return          # the LiDAR still sees it in the V: the camera has misjudged a half-hidden sphere
        if self.state in ('STAGE', 'ENTER', 'REALIGN') and \
                math.hypot(rel_xy[0] - SEAT_X[self.target], rel_xy[1]) > self.AWAY:
            if self._away_at is not None and now - self._away_at < 1.5:
                self.state, self.lost = FAILED, True
                self.message = f'the {self.target.replace("_", " ")} fell out - I can see it on the floor'
            self._away_at = now

    def _bay_in_view(self, pose, points):
        """From the staging point (1.3 m in front of the opening, facing in) the LiDAR must see all three walls.
        Only used for the small sphere: a caged big sphere or cylinder blocks the LiDAR's view straight ahead
        (a cone of +-18..32 deg), which is exactly where the bay is from here."""
        return min(self.bay.walls_seen(pose, points, self.carry_x)) >= 5

    def _lost_the_bay(self, pose, points):
        """The bay is not where we think: our own position estimate has gone wrong (SLAM lost track).
        Find the bay by its shape in the scan and go to its staging point again; give up after 2 tries."""
        self._relocated += 1
        if self._relocated <= 2 and self.bay.find_globally(pose, points, self.carry_x):
            self.goto = GoTo(self.bay.point(-self.STAGE_DIST, self.across), heading=self.bay.heading,
                             carry_x=self.carry_x, max_turn=self.goto.max_turn)
            self.state, self.message = 'STAGE', 'the bay was not where I thought: found it with the LiDAR'
            return 0.0, 0.0, None
        self.state = FAILED
        self.message = 'I have lost track of where I am (the bay is not where I think) - relaunch, or drive me to it'
        return 0.0, 0.0, None

    def in_bay(self, p):
        along, across = self.bay.to_bay([p])[0]
        r = RADIUS[self.target]
        return 0.5 * r < along < self.bay.BACK_X and abs(across) < self.bay.SIDE_Y

    def step(self, pose, now, cage_state='', points=(), cargo=''):
        if self.start is None:
            self.start = now
        if self.state in (DONE, FAILED):
            return 0.0, 0.0, None
        self._cargo = cargo
        # big sphere / cylinder: the LiDAR saw it in the V and now has not for LIDAR_LOST s = it really fell out
        # (e.g. scraped off sideways on a bay wall end, out of the camera's view).  Only once the LiDAR has seen
        # it in the cage at least once, so a LiDAR that never sees it can't make the robot give up.
        if self.target in LIDAR_SEES and self.state in ('STAGE', 'ENTER', 'REALIGN'):
            if cargo.startswith('OK'):
                self._lidar_saw_it, self._lidar_gone = True, None
            elif self._lidar_saw_it:
                self._lidar_gone = now if self._lidar_gone is None else self._lidar_gone
                if now - self._lidar_gone > self.LIDAR_LOST:
                    self.state, self.lost = FAILED, True
                    self.message = f'the {self.target.replace("_", " ")} fell out - the LiDAR no longer sees it in the cage'
                    return 0.0, 0.0, None
        if now - self.start > self.timeout and self.state not in ('CHECK', 'TUCK'):
            self.state, self.message = FAILED, 'timed out on the way to the bay'
            return 0.0, 0.0, None
        x, y, yaw = pose

        # LiDAR: match the bay walls once a second when they are in range
        if self.state in ('STAGE', 'ENTER') and now - self._last_fit > 1.0 and \
                math.hypot(x - self.bay.opening[0], y - self.bay.opening[1]) < 3.5:
            self._last_fit = now
            self.bay.observe_walls(pose, points, self.carry_x)

        if self.state == 'REALIGN':                    # back out to the staging point and line up again
            out = self.goto.step(pose, now, points)
            if not self.goto.done:
                return out
            self.state, self.message = 'ENTER', 'lined up again: driving into the bay'

        if self.state == 'STAGE':
            self.goto.goal = self.bay.point(-self.STAGE_DIST, self.across)
            out = self.goto.step(pose, now, points)
            self.message = 'stuck: wiggling free' if self.goto.escaping else 'carrying it to the bay'
            if not self.goto.done:
                return out
            if self.target not in LIDAR_SEES and not self._bay_in_view(pose, points):
                return self._lost_the_bay(pose, points)
            self.state, self.message = 'ENTER', 'lined up: driving into the bay'

        if self.state == 'ENTER':
            ox, oy = self.bay.opening
            c, s = math.cos(self.bay.heading), math.sin(self.bay.heading)
            along, across = (x - ox) * c + (y - oy) * s, -(x - ox) * s + (y - oy) * c
            if along >= self.enter_to:
                if not self.bay.walls_both_sides(pose, points, self.carry_x):
                    # never let go outside the bay: the walls must be there on both sides
                    # not in the bay: maybe our own position is off (SLAM lost track) - look for the bay's
                    # U shape anywhere in the scan, and line up on what we SEE
                    if self._relocated < 2 and self.bay.find_globally(pose, points, self.carry_x):
                        self._relocated += 1
                        self.message = 'the bay was not where I thought: found it with the LiDAR'
                    self._realigns += 1
                    if self._realigns > 2:
                        self.state, self.message = FAILED, 'cannot confirm the bay walls - not releasing it'
                        return 0.0, 0.0, None
                    self.bay.observe_walls(pose, points, self.carry_x)
                    self.goto = GoTo(self.bay.point(-self.STAGE_DIST, self.across), heading=self.bay.heading,
                                     carry_x=self.carry_x, max_turn=self.goto.max_turn)
                    self.state, self.message = 'REALIGN', 'no bay walls beside me: backing out to line up again'
                    return -0.15, 0.0, None
                self.state, self.message, self._sent = 'RELEASE', 'inside, walls on both sides: releasing it', False
                return 0.0, 0.0, None
            # big sphere: 0.6 m wide (wings 0.74 m) through a 1.0 m opening - only ~13 cm to spare each side.
            # Just before it reaches the opening it must be centred, or the wall end scrapes it out sideways.
            front = along + SEAT_X[self.target] + RADIUS[self.target]
            if self.target == 'large_sphere' and -0.30 < front < -0.05 and \
                    abs(across - self.across) > self.GATE_TOL and self._gate_tries < 2:
                self._gate_tries += 1                     # (after 2 tries it carries on, as before this check)
                self.goto = GoTo(self.bay.point(-self.STAGE_DIST, self.across), heading=self.bay.heading,
                                 carry_x=self.carry_x, max_turn=self.goto.max_turn)
                self.state = 'REALIGN'
                self.message = f'{100 * abs(across - self.across):.0f} cm off-centre at the opening: backing out to line up'
                return -0.15, 0.0, None
            err = wrap(self.bay.heading - yaw) - clamp(1.2 * (across - self.across), -0.25, 0.25)
            return 0.18, clamp(1.5 * err, -0.3, 0.3), None

        if self.state == 'RELEASE':
            if not self._sent:
                self._sent = True
                return 0.0, 0.0, 'release'
            if cage_state.startswith('OPEN'):
                self.state, self.message, self._mark, self._t = 'EXIT', 'released: letting it settle', (x, y), now
            return 0.0, 0.0, None

        if self.state == 'EXIT':
            if now - self._t < 1.0:                    # let it settle before moving away
                return 0.0, 0.0, None
            self.message = 'released: backing out'
            moved = math.hypot(x - self._mark[0], y - self._mark[1])
            if moved >= self.enter_to + 1.0:
                self.state, self.message, self._t, self._seen = 'CHECK', 'checking it is really in the bay', now, None
                return 0.0, 0.0, None
            return (-0.12 if moved < 0.3 else -empty_speed(0.30)), 0.0, None

        if self.state == 'CHECK':
            seen = self._seen is not None and self._seen[1] >= self._t
            if seen and not self.in_bay(self._seen[0]):
                self.state, self.lost = FAILED, True
                self.message = f'the {self.target.replace("_", " ")} rolled out of the bay'
                return 0.0, 0.0, None
            if seen or now - self._t > self.CHECK_TIME:
                self.state, self.message, self._sent = 'TUCK', 'in the bay' if seen else 'not in view - assuming it is in', False
            return 0.0, 0.0, None

        if self.state == 'TUCK':
            if not self._sent:
                self._sent = True
                return 0.0, 0.0, 'stow'
            if cage_state.startswith('STOWED'):
                self.state, self.message = DONE, f'{self.target.replace("_", " ")} delivered'
                self.bay.contents.append(self.target)
            return 0.0, 0.0, None
        return 0.0, 0.0, None


def _seg_dist(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    L = dx * dx + dy * dy
    t = 0.0 if L == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / L))
    return math.hypot(a[0] + t * dx - p[0], a[1] + t * dy - p[1])


class CageReset:
    """Lift the net and pull the boom in (e.g. before going back for an object that fell out)."""

    def __init__(self, timeout=20.0):
        self.state, self.message = 'RESET', 'resetting the cage'
        self.timeout, self.start, self._sent = timeout, None, False

    def step(self, pose, now, cage_state='', points=(), cargo=''):
        if self.start is None:
            self.start = now
        if not self._sent:
            self._sent = True
            return 0.0, 0.0, 'stow'
        if cage_state.startswith('STOWED'):
            self.state, self.message = DONE, 'cage reset'
        elif now - self.start > self.timeout:
            self.state, self.message = FAILED, 'the cage did not reset'
        return 0.0, 0.0, None


class GoPlace:
    """Drive to a named place (home / bay entrance) and face the given heading."""

    def __init__(self, name, goal, heading, carry_x=0.0, timeout=120.0):
        self.name, self.timeout, self.start = name, timeout, None
        self.goto = GoTo(goal, heading=heading, carry_x=carry_x)
        self.state, self.message = 'GO', f'driving to the {name}'

    def step(self, pose, now, cage_state='', points=(), cargo=''):
        if self.start is None:
            self.start = now
        if self.state in (DONE, FAILED):
            return 0.0, 0.0, None
        if now - self.start > self.timeout:
            self.state, self.message = FAILED, f'could not reach the {self.name} (blocked?)'
            return 0.0, 0.0, None
        out = self.goto.step(pose, now, points)
        if self.goto.done:
            self.state, self.message = DONE, f'at the {self.name}'
        return out


# ===================================================================== mission
class Mission:
    """Fetch + deliver each target in turn (big sphere first, so they all fit in the bay).

    An object that cannot be found is skipped.  An object lost on the way to the bay is fetched again
    (after resetting the cage), at most ``retries`` times.
    """

    def __init__(self, targets, bay, lookouts=(), retries=2, hint=None):
        self.todo = sorted(targets, key=lambda n: n != 'large_sphere')
        self.bay, self.lookouts, self.retries = bay, list(lookouts), retries
        self.delivered, self.skipped = [], []
        self._tries = {}
        self._hint = hint                    # where the first target was last seen (a click in RViz)
        self._spot = None
        self.current = None
        self.state, self.message = 'RUNNING', 'starting'
        self._next()

    # the big sphere is picked up facing a point on the bay's centre line, so the carry starts straight
    def bay_line_spot(self, k=0):
        """k-th candidate drop-off spot on the bay's centre line (0 = nearest the bay, then 0.3 m further out)."""
        seat = SEAT_X['large_sphere']
        return self.bay.point(-(DeliverController.STAGE_DIST + 0.3) + seat - 0.3 * k, self.bay.slot('large_sphere')[1])

    @staticmethod
    def corridor_clear(a, b, map_points, half_width, skip=None):
        """No scan point within ``half_width`` of the segment a-b (points within ``skip`` = (centre, r) ignored)."""
        for p in map_points:
            if skip and math.hypot(p[0] - skip[0][0], p[1] - skip[0][1]) < skip[1]:
                continue
            if _seg_dist(p, a, b) < half_width:
                return False
        return True

    def on_bay_line(self, p):
        """Is p already on the bay's centre line, in front of SPOT (so it can be caged facing the bay)?"""
        spot_along, spot_across = self.bay.to_bay([self.bay_line_spot()])[0]
        along, across = self.bay.to_bay([p])[0]
        return abs(across - spot_across) < 0.12 and along <= spot_along + 0.05

    def _pickup_heading(self, est, map_points=()):
        """Heading to pick the big sphere up on: towards a point on the bay's centre line that it can then be
        carried to in a STRAIGHT line (corridor clear of pillars in the scan), with room to line up behind it.
        Caged facing that way, the robot drives off straight and only has to turn gently once, near the bay.
        None = no such line: come in directly."""
        r = RADIUS['large_sphere']
        own = (est, r + 0.08)                              # the sphere's own scan points
        for k in range(6):
            spot = self.bay_line_spot(k)
            if self.on_bay_line(est) and k == 0:
                h = self.bay.heading
            else:
                if math.hypot(spot[0] - est[0], spot[1] - est[1]) < 0.3:
                    continue
                h = math.atan2(spot[1] - est[1], spot[0] - est[0])
            back = (est[0] - math.cos(h) * PICKUP_BACK, est[1] - math.sin(h) * PICKUP_BACK)
            carry_ok = self.on_bay_line(est) or self.corridor_clear(est, spot, map_points, r + 0.20, own)
            lineup_ok = self.corridor_clear(back, est, map_points, 0.36, own)
            if carry_ok and lineup_ok:
                self._spot = spot
                return h
        return None

    def _fetch(self):
        approach = None
        if self.todo[0] == 'large_sphere':
            approach = self._pickup_heading
        self.current = FetchController(self.todo[0], lookouts=self.lookouts, hint=self._hint, approach_fn=approach)
        self._hint = None

    def _next(self):
        if not self.todo:
            self.state = DONE
            self.message = (f'delivered: {", ".join(self.delivered) or "nothing"}'
                            + (f'; not found: {", ".join(self.skipped)}' if self.skipped else ''))
            self.current = None
            return
        self._fetch()

    @property
    def target(self):
        return self.todo[0] if self.todo else None

    @property
    def phase(self):
        if self.current is None:
            return self.state
        kind = {FetchController: 'fetch', DeliverController: 'deliver', CageReset: 'reset'}[type(self.current)]
        return f'{kind} {self.target}: {self.current.state}'

    @property
    def carrying(self):
        """The object in the cage right now (or None)."""
        if isinstance(self.current, DeliverController) and \
                self.current.state in ('STAGE', 'ENTER', 'REALIGN'):
            return self.target
        return None

    def observe_object(self, name, pose, rel_xy, now):
        if isinstance(self.current, FetchController) and self.bay.contains(to_map(pose, rel_xy)):
            return          # already in the bay: never go fetching inside it (walls all round - it tipped there)
        if isinstance(self.current, (FetchController, DeliverController)) and name == self.current.target:
            self.current.observe(pose, rel_xy, now)

    def observe_strip(self, pose, rel_xy):
        self.bay.observe_strip(pose, rel_xy)

    def step(self, pose, now, cage_state='', points=(), cargo=''):
        if self.current is None:
            return 0.0, 0.0, None
        out = self.current.step(pose, now, cage_state, points, cargo)
        self.message = self.current.message
        cur = self.current
        if cur.state == DONE:
            if isinstance(cur, FetchController):
                # (v8 tried putting the big sphere down on the bay line and picking it up again: on open floor
                #  the ball rolls away at the slightest touch - so it is only ever let go inside the bay)
                lined_up = cur.target == 'large_sphere' and cur.approach_heading is not None and \
                    abs(wrap(cur.approach_heading - self.bay.heading)) < 0.2
                self.current = DeliverController(self.todo[0], self.bay, lined_up=lined_up)
            elif isinstance(cur, CageReset):
                self._fetch()
            else:
                self.delivered.append(self.todo.pop(0))
                self._next()
        elif cur.state == FAILED:
            if isinstance(cur, DeliverController) and cur.lost:
                n = self._tries.get(self.target, 0) + 1
                self._tries[self.target] = n
                if n <= self.retries:
                    self.current = CageReset()          # then fetch it again
                    self.message = f'{cur.message}: going back for it (try {n} of {self.retries})'
                else:
                    self.skipped.append(self.todo.pop(0))
                    self._next()
            elif isinstance(cur, (DeliverController, CageReset)):
                self.state, self.message, self.current = FAILED, cur.message, None
            else:
                self.skipped.append(self.todo.pop(0))
                self._next()
        return out
