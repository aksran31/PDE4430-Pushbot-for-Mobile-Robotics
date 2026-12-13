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


def tilt_angle(qx, qy, qz, qw):
    """How far the robot leans from upright (rad), from its orientation quaternion: angle between its z
    axis and vertical.  Used by the tilt guard."""
    up_z = 1.0 - 2.0 * (qx * qx + qy * qy)        # z component of the robot's own z axis
    return math.acos(clamp(up_z, -1.0, 1.0))


TILT_LIMIT = math.radians(12)                     # past this the robot is starting to tip: stop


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


def sweep_blocked(points, carry_x, margin=0.15):
    """Would turning on the spot swing the caged object / net into something?

    With an object caged, the robot reaches out to ``carry_x`` (+ the net arms); turning sweeps a circle of
    that radius.  Points inside it - except the caged object itself, straight ahead - are in the way.
    """
    reach = carry_x + margin
    for px, py in points or ():
        if px < carry_x + 0.08 and px > 0.0 and abs(py) < 0.36:
            continue                                   # the caged object / net
        if math.hypot(px, py) < reach and px > -0.30:
            return True
    return False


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
        return 0.15 * scale, clamp(turn, -0.4, 0.4)


class GoTo:
    """Drive to a map-frame point, round obstacles, then face ``heading`` (or None)."""

    def __init__(self, goal, heading=None, tol=0.12, max_speed=0.30, max_turn=0.7, carry_x=0.0):
        self.goal, self.heading, self.tol = goal, heading, tol
        self.max_speed, self.max_turn, self.carry_x = max_speed, max_turn, carry_x
        self.state = 'DRIVE'
        self.detour = Detour(carry_x=carry_x)
        self._best, self._best_t = None, None

    def step(self, pose, now, points=()):
        x, y, yaw = pose
        rx, ry = to_robot(pose, self.goal)
        dist, bearing = math.hypot(rx, ry), math.atan2(ry, rx)

        if self.state == 'DRIVE':
            if dist < self.tol:
                self.state = 'FACE' if self.heading is not None else 'DONE'
            else:
                if self.detour.active:
                    lin, ang = self.detour.step(pose, points)
                    return lin, clamp(ang, -self.max_turn, self.max_turn), None
                if self._best is None or dist < self._best - 0.10:     # progress watchdog
                    self._best, self._best_t = dist, now
                if abs(bearing) > 0.6:
                    # turn on the spot towards the goal - but with something in the cage, the cage sweeps a
                    # wide circle: if anything is inside that circle, back away from it first
                    self._best_t = now
                    if self.carry_x and sweep_blocked(points, self.carry_x):
                        return -0.12, 0.0, None
                    return 0.0, (1 if bearing > 0 else -1) * min(0.6, self.max_turn), None
                turn_avoid, scale, blocked = avoid(points, carry_x=self.carry_x)
                if blocked or now - self._best_t > 12.0:
                    self._best_t = now
                    self.detour.start(pose, turn_avoid if blocked else -bearing)
                    return 0.0, 0.0, None
                lin = clamp(0.6 * dist, 0.08, self.max_speed) * scale
                return lin, clamp(1.8 * bearing + turn_avoid, -self.max_turn, self.max_turn), None

        if self.state == 'FACE':
            err = wrap(self.heading - yaw)
            if abs(err) < 0.03:
                self.state = 'DONE'
            else:
                w = clamp(1.5 * err, -self.max_turn, self.max_turn) if abs(err) > 0.1 else math.copysign(0.08, err)
                return 0.0, w, None
        return 0.0, 0.0, None

    @property
    def done(self):
        return self.state == 'DONE'


# ===================================================================== fetch
class FetchController:
    """Find ``target`` with the camera, drive up to it, seat it in the V and cage it.

    SEARCH   turn on the spot (one full turn) looking for it
    ROAM     not seen: drive to the nearest unvisited look-out point, then SEARCH again
    TURN     face the object
    APPROACH drive towards it, steering to keep it centred and round obstacles, slowing down near it
    COMMIT   last ~0.35 m on odometry (the object has dropped out of the image); stops early if the LiDAR
             already sees the big sphere / cylinder sitting in the V
    CAGE     close the web cage (stand still: the net goes out past the object, drops and pulls it in)
    BACKOFF  net BLOCKED: reverse a little, then COMMIT + CAGE once more
    """

    def __init__(self, target, lookouts=(), search_turn=0.5, max_speed=0.25, min_speed=0.06, commit_dist=0.35,
                 push_extra=0.04, creep=0.0, stale=1.0, timeout=300.0):
        if target not in SEAT_X:
            raise ValueError(f'unknown target {target}')
        self.target, self.lookouts = target, list(lookouts)
        self.p = dict(search_turn=search_turn, max_speed=max_speed, min_speed=min_speed,
                      commit_dist=commit_dist, push_extra=push_extra, creep=creep, stale=stale, timeout=timeout)
        self.state, self.message = 'SEARCH', f'looking for the {target.replace("_", " ")}'
        self.est = None
        self.last_seen = self.start = None
        self._searched, self._last_yaw = 0.0, None
        self._roam = None
        self._mark, self._todo = None, 0.0
        self._cage_sent = self._retried = False
        self.detour = Detour()

    def observe(self, pose, rel_xy, now):
        """A camera sighting of the target at ``rel_xy`` (robot frame)."""
        if self.state in ('COMMIT', 'CAGE', 'BACKOFF', DONE, FAILED):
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

        if self.state in ('SEARCH', 'ROAM') and seen:
            self.state, self.message = 'TURN', 'found it: turning to face it'

        if self.state == 'SEARCH':
            if self._last_yaw is not None:
                self._searched += abs(wrap(yaw - self._last_yaw))
            self._last_yaw = yaw
            if self._searched < 2 * math.pi + 0.3:
                return 0.0, p['search_turn'], None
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

        if self.state == 'APPROACH':
            to_go = rng - SEAT_X[self.target]
            if seated_by_lidar(self.target, points):
                return self._start_cage('the LiDAR sees it in the V: closing the web cage')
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
                lin = clamp(0.5 * to_go, p['min_speed'], p['max_speed']) * scale
                return lin, clamp(1.5 * bearing + turn_avoid, -0.5, 0.5), None

        if self.state == 'COMMIT':
            if seated_by_lidar(self.target, points) or math.hypot(x - self._mark[0], y - self._mark[1]) >= self._todo:
                return self._start_cage('seated: closing the web cage')
            return p['min_speed'], clamp(bearing, -0.2, 0.2), None

        if self.state == 'CAGE':
            if not self._cage_sent:
                self._cage_sent = True
                return p['creep'], 0.0, CAGE_CMD[self.target]
            if cage_state.startswith('CAGED'):
                self.state, self.message = DONE, 'caged'
                return 0.0, 0.0, None
            if cage_state.startswith('BLOCKED') or cage_state.startswith('STUCK'):
                if self._retried:
                    return self._fail('the net could not close twice - check the object is in the V')
                self._retried = True
                self.state, self.message = 'BACKOFF', 'net blocked: backing off to try again'
                self._mark, self._todo = (x, y), 0.15
                return 0.0, 0.0, None
            return p['creep'], 0.0, None

        if self.state == 'BACKOFF':
            if math.hypot(x - self._mark[0], y - self._mark[1]) >= self._todo:
                self.state, self.message = 'COMMIT', 'trying again'
                self._mark, self._todo = (x, y), 0.15 + p['push_extra']
                return 0.0, 0.0, None
            return -p['min_speed'], 0.0, None
        return 0.0, 0.0, None

    def _start_cage(self, why):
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
        self.heading = wrap(self.heading + 0.5 * dyaw)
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
        left = np.count_nonzero(near & (b[:, 1] > 0.40) & (b[:, 1] < 0.72))
        right = np.count_nonzero(near & (b[:, 1] < -0.40) & (b[:, 1] > -0.72))
        return bool(left >= 4 and right >= 4)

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
    EXIT     reverse straight out
    TUCK     boom in, ready for the next object
    While STAGE / ENTER run, the cargo is watched: if it is missing for 1.5 s, stop and report it lost.
    """
    STAGE_DIST = 1.3
    LOST_AFTER = 1.5

    def __init__(self, target, bay, timeout=240.0):
        self.target, self.bay, self.timeout = target, bay, timeout
        seat = SEAT_X[target]
        self.carry_x = geo.net_x('large' if target == 'large_sphere' else 'small')
        along, self.across = bay.slot(target)
        self.enter_to = along - seat
        # turn gently with the big sphere: it is heavy and sticks out in front
        self.goto = GoTo(bay.point(-self.STAGE_DIST, self.across), heading=bay.heading, carry_x=self.carry_x,
                         max_turn=0.45 if target == 'large_sphere' else 0.7)
        self.state, self.message = 'STAGE', 'carrying it to the bay'
        self.start = None
        self.lost = False
        self._last_fit = -9.0
        self._realigns = 0
        self._missing_since = None
        self._sent = False
        self._mark = None

    def step(self, pose, now, cage_state='', points=(), cargo=''):
        if self.start is None:
            self.start = now
        if self.state in (DONE, FAILED):
            return 0.0, 0.0, None
        if now - self.start > self.timeout:
            self.state, self.message = FAILED, 'timed out on the way to the bay'
            return 0.0, 0.0, None
        x, y, yaw = pose

        if self.state in ('STAGE', 'ENTER', 'REALIGN'):
            if cargo == 'LOST':
                self._missing_since = self._missing_since if self._missing_since is not None else now
                if now - self._missing_since > self.LOST_AFTER:
                    self.state, self.lost = FAILED, True
                    self.message = f'the {self.target.replace("_", " ")} is no longer in the cage'
                    return 0.0, 0.0, None
            else:
                self._missing_since = None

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
            if not self.goto.done:
                return out
            self.state, self.message = 'ENTER', 'lined up: driving into the bay'

        if self.state == 'ENTER':
            ox, oy = self.bay.opening
            c, s = math.cos(self.bay.heading), math.sin(self.bay.heading)
            along, across = (x - ox) * c + (y - oy) * s, -(x - ox) * s + (y - oy) * c
            if along >= self.enter_to:
                if not self.bay.walls_both_sides(pose, points, self.carry_x):
                    # never let go outside the bay: the walls must be there on both sides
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
            err = wrap(self.bay.heading - yaw) - clamp(1.2 * (across - self.across), -0.25, 0.25)
            return 0.15, clamp(1.5 * err, -0.3, 0.3), None

        if self.state == 'RELEASE':
            if not self._sent:
                self._sent = True
                return 0.0, 0.0, 'release'
            if cage_state.startswith('OPEN'):
                self.state, self.message, self._mark = 'EXIT', 'released: backing out', (x, y)
            return 0.0, 0.0, None

        if self.state == 'EXIT':
            if math.hypot(x - self._mark[0], y - self._mark[1]) >= self.enter_to + 1.0:
                self.state, self.message, self._sent = 'TUCK', 'tucking the cage', False
                return 0.0, 0.0, None
            return -0.18, 0.0, None

        if self.state == 'TUCK':
            if not self._sent:
                self._sent = True
                return 0.0, 0.0, 'stow'
            if cage_state.startswith('STOWED'):
                self.state, self.message = DONE, f'{self.target.replace("_", " ")} delivered'
                self.bay.contents.append(self.target)
            return 0.0, 0.0, None
        return 0.0, 0.0, None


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

    def __init__(self, name, goal, heading, carry_x=0.0):
        self.name = name
        self.goto = GoTo(goal, heading=heading, carry_x=carry_x)
        self.state, self.message = 'GO', f'driving to the {name}'

    def step(self, pose, now, cage_state='', points=(), cargo=''):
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

    def __init__(self, targets, bay, lookouts=(), retries=2):
        self.todo = sorted(targets, key=lambda n: n != 'large_sphere')
        self.bay, self.lookouts, self.retries = bay, list(lookouts), retries
        self.delivered, self.skipped = [], []
        self._tries = {}
        self.current = None
        self.state, self.message = 'RUNNING', 'starting'
        self._next()

    def _fetch(self):
        self.current = FetchController(self.todo[0], lookouts=self.lookouts)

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
        if isinstance(self.current, DeliverController) and self.current.state in ('STAGE', 'ENTER', 'REALIGN'):
            return self.target
        return None

    def observe_object(self, name, pose, rel_xy, now):
        if isinstance(self.current, FetchController) and name == self.current.target:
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
                self.current = DeliverController(self.todo[0], self.bay)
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
            elif isinstance(cur, DeliverController) or isinstance(cur, CageReset):
                self.state, self.message, self.current = FAILED, cur.message, None
            else:
                self.skipped.append(self.todo.pop(0))
                self._next()
        return out
