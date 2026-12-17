"""cage_geometry.py - where the web net must be to cage each object (pure Python, no ROS).

To cage an object the robot:
  1. pushes it into the fixed V cradle (it rolls / slides to the middle),
  2. slides the boom out PAST the object (PULL_SLACK beyond the cage pose), so the net is over clear floor,
  3. drops the net to the hold height: the large sphere's equator (0.30 m), or 0.16 m for the small ones -
     the 0.16 m tall net then spans 0.08 - 0.24 m: across the small sphere's equator (0.10 m) AND across the
     cylinder's centre of mass (0.20 m), so a carried cylinder is held where it would tip, not below it.
  4. pulls the boom back in to the cage pose: the net closes round the object and draws it snugly into the V.
     (Idea from testing: dropping the net right in front of the object could land it ON a sphere that had
     rolled forward a few cm.  Dropping it in clear space and pulling it in cannot.)
Cradle V behind and net V in front then form a closed diamond round the object.

Joint order (as cage_controller expects): (boom_1, boom_2, gate).  Both boom stages take half the reach.
The numbers below must equal the xacro properties of the same name in urdf/webslinger.urdf.xacro;
tools/check_footprint.py checks the same poses on the real URDF in 3-D.
"""
import math
from dataclasses import dataclass

# ---- robot dimensions (metres) ----
CR_AX = 0.13            # V cradle apex x (from the wheel axle, forward)
CR_LX = 0.22            # V cradle lip x
CR_LY = 0.21            # V cradle lip |y|
CR_T = 0.015            # cradle plate thickness
GATE_T = 0.012          # net plate thickness
GATE_H = 0.16           # net height
NET_HALF = 0.10         # net centre plate |y|
NET_TIP_Y = 0.225       # net arm tips |y|
NET_SWEEP = 0.09        # arm tips are this far behind the centre plate
GATE_STOWED_X = 0.19    # net centre plate x when the boom is retracted (mast_x + boom_len - 0.01)
GATE_UP_Z = 0.72        # net centre height when raised
BOOM_STROKE = 0.36      # travel of EACH boom stage
GATE_DROP_MAX = 0.64    # gate_joint upper limit

CLEARANCE = 0.012       # gap between the object and the lowered net: a cage, not a clamp
PULL_SLACK = 0.15       # the net is dropped this far beyond its cage pose, then pulled in


@dataclass(frozen=True)
class CageObject:
    name: str
    radius: float
    height: float
    hold_z: float       # net centre height when caged


OBJECTS = {
    'small': CageObject('small sphere / cylinder', radius=0.10, height=0.40, hold_z=0.16),
    'large': CageObject('large sphere', radius=0.30, height=0.60, hold_z=0.30),
}
SMALL_RADIUS, LARGE_RADIUS = OBJECTS['small'].radius, OBJECTS['large'].radius


def v_half_angle() -> float:
    """Angle (rad) between one V arm and the robot's lateral (y) axis."""
    return math.atan2(CR_LX - CR_AX, CR_LY)


def seat_x(radius: float) -> float:
    """x of the centre of a round object (sphere or upright cylinder) resting in the V."""
    return CR_AX + (radius + CR_T / 2.0) / math.cos(v_half_angle())


def net_x(kind: str) -> float:
    """x of the net's centre plate when it cages ``kind``."""
    obj = OBJECTS[kind]
    return seat_x(obj.radius) + obj.radius + CLEARANCE + GATE_T / 2.0


def cage_joints(kind: str) -> tuple:
    """Joint targets (boom_1, boom_2, gate) that cage ``kind`` ('small' or 'large')."""
    reach = net_x(kind) - GATE_STOWED_X
    drop = GATE_UP_Z - OBJECTS[kind].hold_z
    if not 0.0 <= reach <= 2 * BOOM_STROKE:
        raise ValueError(f'{kind}: boom reach {reach:.3f} m is outside 0..{2 * BOOM_STROKE} m')
    if not 0.0 <= drop <= GATE_DROP_MAX:
        raise ValueError(f'{kind}: gate drop {drop:.3f} m is outside 0..{GATE_DROP_MAX} m')
    return (round(reach / 2, 4), round(reach / 2, 4), round(drop, 4))


def open_joints(kind: str) -> tuple:
    """Boom out to the cage pose for ``kind`` with the net fully UP."""
    b1, b2, _ = cage_joints(kind)
    return (b1, b2, 0.0)


def pull_out_joints(kind: str) -> tuple:
    """Boom out PULL_SLACK beyond the cage pose (as far as the boom goes), net UP: where the net is dropped."""
    b1, b2, _ = cage_joints(kind)
    half = min(b1 + PULL_SLACK / 2, BOOM_STROKE)
    return (round(half, 4), round(half, 4), 0.0)


def net_gap_to_object(kind: str) -> float:
    """Smallest horizontal gap (m) between the caged object and the net's three plates (> 0 = not touching).

    Checked at the object's widest point; a sphere is narrower above and below it.
    """
    obj = OBJECTS[kind]
    cx, r = seat_x(obj.radius), obj.radius
    nx = net_x(kind)                                      # centre line of the centre plate
    segments = [((nx, -NET_HALF), (nx, NET_HALF)),
                ((nx, NET_HALF), (nx - NET_SWEEP, NET_TIP_Y)),
                ((nx, -NET_HALF), (nx - NET_SWEEP, -NET_TIP_Y))]
    best = 9.0
    for (ax, ay), (bx, by) in segments:
        dx, dy = bx - ax, by - ay
        t = max(0.0, min(1.0, ((cx - ax) * dx + (0 - ay) * dy) / (dx * dx + dy * dy)))
        best = min(best, math.hypot(ax + t * dx - cx, ay + t * dy) - r)
    return best - GATE_T / 2.0


STOWED = (0.0, 0.0, 0.0)     # spawn pose: everything inside the 0.5 m footprint


# ===================================================================== side "web wings" (big sphere only)
# Two flat flaps hinged just outside the cradle lips.  Folded back along the robot's sides at spawn (inside the
# 0.5 m footprint); after the big sphere is caged they swing forward round its sides, which is where the net
# and the cradle do not reach (its widest point sits half-way between them).  They hang below the LiDAR's
# scan plane (0.37 m) and cover the sphere's equator (0.30 m).
WING_HINGE = (0.215, 0.224)   # hinge (x, |y|) - just outside the cradle lip
WING_LEN = 0.30
WING_T = 0.012
WING_Z = (0.18, 0.34)         # bottom / top above the ground
WING_CLEARANCE = 0.008        # gap to the big sphere when closed: holds it, does not squeeze it
WING_RELEASE_DIR = 50.0       # deg: opened for release - clear of the sphere, still inside the bay walls

# Wing TIPS (v11b): a second flap hinged at the end of each wing.  The wing alone only touches the big sphere
# behind its widest point and the net only holds the front, which left ~60 deg open on each side: turning, the
# sphere rolled out forwards-sideways through it.  The tip folds round the front of the sphere and closes that
# gap, so the sphere is ringed all the way round.  Folded flat along the wing's inner face at spawn (inside the
# footprint); swung out while the wing is still folded back, then the wing closes with the tip already open.
TIP_LEN = 0.20
TIP_OFFSET = 0.016            # tip hinge sits this far to the side of the wing (the two plates stack when folded)
TIP_HINGE_X = 0.008           # ... and this far past the wing's end


def _seg_point(a, b, p):
    dx, dy = b[0] - a[0], b[1] - a[1]
    t = max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / (dx * dx + dy * dy)))
    return math.hypot(a[0] + t * dx - p[0], a[1] + t * dy - p[1])


def wing_tip(direction_deg: float) -> tuple:
    """Tip of the LEFT wing when it points ``direction_deg`` (0 = straight ahead, 180 = folded back)."""
    a = math.radians(direction_deg)
    return WING_HINGE[0] + WING_LEN * math.cos(a), WING_HINGE[1] + WING_LEN * math.sin(a)


def wing_gap(direction_deg: float) -> float:
    """Gap (m) between the left wing's inner face and the caged big sphere (< 0 = they would overlap)."""
    centre = (seat_x(LARGE_RADIUS), 0.0)
    return _seg_point(WING_HINGE, wing_tip(direction_deg), centre) - LARGE_RADIUS - WING_T / 2.0


def wing_closed_dir() -> float:
    """Direction (deg) at which the wing closes to WING_CLEARANCE from the big sphere (found by bisection:
    the gap shrinks as the wing swings in from the side)."""
    lo, hi = 0.0, 90.0                  # lo: overlapping, hi: wide open
    for _ in range(60):
        mid = (lo + hi) / 2
        if wing_gap(mid) < WING_CLEARANCE:
            lo = mid
        else:
            hi = mid
    return hi


WING_DIRS = {'stowed': 180.0, 'ready': 180.0, 'release': WING_RELEASE_DIR}


def _rot(q, v):
    return math.cos(q) * v[0] - math.sin(q) * v[1], math.sin(q) * v[0] + math.cos(q) * v[1]


def tip_segment(q_wing: float, q_tip: float) -> tuple:
    """LEFT wing tip flap as a segment ((x, y), (x, y)) for the wing / tip joint angles (rad)."""
    j = _rot(q_wing, (-(WING_LEN + TIP_HINGE_X), -TIP_OFFSET))
    a = (WING_HINGE[0] + j[0], WING_HINGE[1] + j[1])
    d = _rot(q_wing + q_tip, (1.0, 0.0))
    return a, (a[0] + TIP_LEN * d[0], a[1] + TIP_LEN * d[1])


def tip_gap(q_wing: float, q_tip: float) -> float:
    """Gap (m) between the left tip flap and the caged big sphere."""
    a, b = tip_segment(q_wing, q_tip)
    return _seg_point(a, b, (seat_x(LARGE_RADIUS), 0.0)) - LARGE_RADIUS - WING_T / 2.0


def _wing_q(direction_deg: float) -> float:
    return math.radians(direction_deg - 180.0)


def tip_closed_angle() -> float:
    """Tip joint angle (rad) at which the open tip comes to WING_CLEARANCE from the sphere, wing closed."""
    qw = _wing_q(wing_closed_dir())
    lo, hi = math.radians(90.0), math.radians(150.0)      # lo: into the sphere, hi: further out
    for _ in range(60):
        mid = (lo + hi) / 2
        if tip_gap(qw, mid) < WING_CLEARANCE:
            lo = mid
        else:
            hi = mid
    return hi


def wing_joints(pose: str) -> tuple:
    """(wing_left, wing_right, tip_left, tip_right) joint angles (rad) for
      'stowed'  wings folded back, tips folded flat         (spawn)
      'ready'   wings folded back, tips swung open          (first step of closing, last of folding)
      'closed'  wings and tips round the big sphere
      'release' wings part-way open, tips open
    Joint 0 = folded.  The left wing turns clockwise (negative) to swing forward, its tip anticlockwise;
    the right side mirrors both."""
    d = wing_closed_dir() if pose == 'closed' else WING_DIRS[pose]
    q = _wing_q(d)
    t = 0.0 if pose == 'stowed' else tip_closed_angle()
    return q, -q, t, -t
