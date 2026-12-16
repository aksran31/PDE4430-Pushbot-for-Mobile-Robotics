#!/usr/bin/env python3
"""check_stability.py - will the robot tip over?  Centre of mass vs the wheels and casters.

    xacro urdf/webslinger.urdf.xacro > /tmp/webslinger.urdf
    python3 tools/check_stability.py /tmp/webslinger.urdf

The robot stands on its two wheels and three casters; seen from above they form the "support polygon".
It only stays upright while its centre of mass (CoM) is inside that polygon, and the further inside, the
bigger the push it takes to tip it.  The boom reaching out round the big sphere moves the CoM forward, so this
prints the margin (CoM -> nearest edge) stowed and with the big sphere caged, and the sideways push at the
sphere's height (0.30 m) that would tip it:  push = weight x margin / 0.30.
(The caged sphere itself rests on the floor, so its weight does not count.)

v8 history: front casters at (0.09, +-0.12) gave 6.6 cm caged (~14 N push) and the robot tipped over twice;
at (0.15, +-0.17) it is 12.5 cm (~27 N).
"""
import argparse
import os
import sys
import xml.etree.ElementTree as ET

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import check_footprint as cf  # noqa: E402  (same folder: URDF loading + forward kinematics)


def masses(path):
    """{link: (mass, centre of mass in the link frame as [x, y, z, 1])} from the URDF <inertial> tags."""
    out = {}
    for link in ET.parse(path).getroot().findall('link'):
        i = link.find('inertial')
        if i is None:
            continue
        o = i.find('origin')
        xyz = [float(v) for v in o.get('xyz').split()] if o is not None and o.get('xyz') else [0.0, 0.0, 0.0]
        out[link.get('name')] = (float(i.find('mass').get('value')), np.array(xyz + [1.0]))
    return out


def centre_of_mass(joints, inertials, q):
    poses = cf.link_poses(joints, q)
    total, s = 0.0, np.zeros(3)
    for name, (m, p) in inertials.items():
        total += m
        s += m * (poses[name] @ p)[:3]
    return total, s / total


def hull(points):
    """Convex hull (anticlockwise) of 2-D points - monotone chain."""
    pts = sorted(set(points))

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lower, upper = [], []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    for p in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return lower[:-1] + upper[:-1]


def margin(poly, c):
    """Distance from point c to the nearest polygon edge (negative = outside = it falls over)."""
    best = 9.0
    for a, b in zip(poly, poly[1:] + poly[:1]):
        ex, ey = b[0] - a[0], b[1] - a[1]
        best = min(best, (ex * (c[1] - a[1]) - ey * (c[0] - a[0])) / np.hypot(ex, ey))
    return best


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('urdf')
    a = ap.parse_args()
    links, joints = cf.load(a.urdf)
    inertials = masses(a.urdf)
    poses = cf.link_poses(joints, {})
    contacts = [(round(float(poses[n][0, 3]), 3), round(float(poses[n][1, 3]), 3))
                for n in poses if 'wheel' in n or 'caster' in n]
    poly = hull(contacts)
    print('support points (x, y):', contacts)
    ok = True
    for name, q in [('stowed', {}), ('big sphere caged', cf.cage_pose('large_sphere', links, joints))]:
        m, c = centre_of_mass(joints, inertials, q)
        d = margin(poly, c)
        push = m * 9.81 * d / 0.30
        good = d > 0.10
        ok &= good
        print(f'  {name:17s} mass {m:.2f} kg  CoM x {c[0]:+.3f} y {c[1]:+.3f}  margin {d:.3f} m  '
              f'-> a ~{push:.0f} N sideways push at 0.30 m tips it   {"PASS" if good else "FAIL (< 10 cm)"}')
    print('RESULT:', 'PASS' if ok else 'FAIL')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
