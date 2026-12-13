"""cage_geometry.py - where the web cage must be for each object (pure Python, no ROS).

The robot carries a FIXED V cradle at the front, a telescoping BOOM above it and a DROP GATE that
hangs from the boom tip.  To cage an object we:
  1. push it into the V (it centres itself in the V),
  2. slide the boom out until the gate is just in front of the object,
  3. drop the gate to the height where it can push the object back (the equator for a sphere,
     low on the cylinder so it never tips).

This module turns the robot dimensions (same numbers as urdf/webslinger.urdf.xacro) into the three
joint values ``[boom_1, boom_2, gate]`` for each object.  tools/check_footprint.py checks the same
poses against the real URDF in 3-D.
"""
import math
from dataclasses import dataclass

# ---- robot dimensions (metres) - keep equal to the xacro properties of the same name ----
CR_AX = 0.13            # V cradle apex x (from the wheel axle, forward)
CR_LX = 0.22            # V cradle lip x
CR_LY = 0.21            # V cradle lip |y|
CR_T = 0.015            # cradle plate thickness
GATE_T = 0.02           # gate plate thickness
GATE_STOWED_X = 0.20    # gate centre x when the boom is retracted  (mast_x + boom_len - 0.01)
GATE_UP_Z = 0.69        # gate centre height when raised
BOOM_STROKE = 0.32      # travel of EACH boom stage
GATE_DROP_MAX = 0.60    # gate joint upper limit

CLEARANCE = 0.012       # gap left between the object and the lowered gate: a cage, not a clamp


@dataclass(frozen=True)
class CageObject:
    """One coursework object: radius and height (m), and the height to hold it at."""
    name: str
    radius: float
    height: float
    hold_z: float       # gate centre height when caged


# The three assessment objects (assessment_bay README).  The cylinder is held LOW (0.10 m),
# well under its 0.20 m centre of mass, so the gate can never tip it over.
OBJECTS = {
    'small': CageObject('small sphere / cylinder', radius=0.10, height=0.40, hold_z=0.10),
    'large': CageObject('large sphere', radius=0.30, height=0.60, hold_z=0.29),
}


def v_half_angle() -> float:
    """Angle (rad) between one V arm and the robot's lateral (y) axis."""
    return math.atan2(CR_LX - CR_AX, CR_LY)


def seat_x(radius: float) -> float:
    """x of the centre of a round object (sphere or upright cylinder) resting in the V.

    The object touches the inner face of both arms.  Its centre is (radius + half plate thickness)
    away from each arm's centre line, which puts it on the robot's centre line at this distance.
    """
    return CR_AX + (radius + CR_T / 2.0) / math.cos(v_half_angle())


def cage_joints(kind: str) -> tuple:
    """Joint targets ``(boom_1, boom_2, gate)`` that cage an object of ``kind`` ('small' or 'large').

    Both boom stages take half of the reach each.
    """
    obj = OBJECTS[kind]
    gate_x = seat_x(obj.radius) + obj.radius + CLEARANCE + GATE_T / 2.0
    reach = gate_x - GATE_STOWED_X
    drop = GATE_UP_Z - obj.hold_z
    if not 0.0 <= reach <= 2 * BOOM_STROKE:
        raise ValueError(f'{kind}: boom reach {reach:.3f} m is outside 0..{2 * BOOM_STROKE} m')
    if not 0.0 <= drop <= GATE_DROP_MAX:
        raise ValueError(f'{kind}: gate drop {drop:.3f} m is outside 0..{GATE_DROP_MAX} m')
    return (round(reach / 2.0, 4), round(reach / 2.0, 4), round(drop, 4))


def open_joints(kind: str) -> tuple:
    """Boom out for ``kind`` but gate fully UP: the pose for approaching / releasing."""
    b1, b2, _ = cage_joints(kind)
    return (b1, b2, 0.0)


STOWED = (0.0, 0.0, 0.0)     # spawn pose: everything inside the 0.5 m footprint
