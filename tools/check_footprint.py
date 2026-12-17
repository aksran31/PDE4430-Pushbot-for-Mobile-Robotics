#!/usr/bin/env python3
"""check_footprint.py - measure the robot straight from its URDF (no ROS needed).

    xacro urdf/webslinger.urdf.xacro > /tmp/webslinger.urdf        # in WSL, after sourcing ROS
    python3 tools/check_footprint.py /tmp/webslinger.urdf            # prints extents, PASS/FAIL
    python3 tools/check_footprint.py /tmp/webslinger.urdf --draw images/footprint.png

What it does
------------
1. Parses every <link> (box / cylinder / sphere geometry, visual AND collision) and every <joint>.
2. Forward kinematics: walks the tree from base_footprint, applying each joint's <origin> and, for
   moving joints, the joint value (prismatic = slide along <axis>, revolute = rotate about it).
3. Takes the 3-D corners of every shape and projects them onto the floor -> the robot's footprint.
4. Checks the STOWED pose (all joints 0) fits the 0.5 m x 0.5 m start pad, centred on base_footprint
   (that is the point the launch file spawns at the pad centre), and checks:
     - the CAGE pose for each object: net raised clears the object, net lowered sits just round it
       (all three net plates) without touching it.
"""
import argparse
import math
import sys
import xml.etree.ElementTree as ET

import numpy as np

PAD = 0.50                    # start pad side (m)
# Objects (coursework world README) and where they sit once pushed into the V cradle.
# The seat is computed from the cradle geometry: apex at x = CR_AX, arms at +-CR_HALF from the x axis.
CR_AX, CR_LX, CR_LY, CR_T = 0.13, 0.22, 0.21, 0.015     # keep equal to urdf cr_* properties
OBJECTS = {'small_sphere': ('sphere', 0.10, 0.20), 'cylinder': ('cylinder', 0.10, 0.40),
           'large_sphere': ('sphere', 0.30, 0.60)}


def seat_x(radius):
    """x of the centre of a round object resting in the V (touching both arm faces)."""
    half = math.atan2(CR_LX - CR_AX, CR_LY)          # angle between an arm and the lateral (y) axis
    return CR_AX + (radius + CR_T / 2) / math.cos(half)


# ---------------------------------------------------------------------------- maths
def rpy_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def transform(xyz, rpy):
    T = np.eye(4)
    T[:3, :3] = rpy_matrix(*rpy)
    T[:3, 3] = xyz
    return T


def axis_angle(axis, a):
    k = np.asarray(axis, float) / np.linalg.norm(axis)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    T = np.eye(4)
    T[:3, :3] = np.eye(3) + math.sin(a) * K + (1 - math.cos(a)) * K @ K
    return T


def parse_origin(el):
    o = el.find('origin') if el is not None else None
    if o is None:
        return transform((0, 0, 0), (0, 0, 0))
    xyz = [float(v) for v in o.get('xyz', '0 0 0').split()]
    rpy = [float(v) for v in o.get('rpy', '0 0 0').split()]
    return transform(xyz, rpy)


# ---------------------------------------------------------------------------- URDF
def load(path):
    root = ET.parse(path).getroot()
    links = {}
    for link in root.findall('link'):
        shapes = []
        for kind in ('visual', 'collision'):
            for el in link.findall(kind):
                g = el.find('geometry')
                if g is None or len(g) == 0:
                    continue
                shapes.append((kind, parse_origin(el), g[0]))
        links[link.get('name')] = shapes
    joints = []
    for j in root.findall('joint'):
        ax = j.find('axis')
        lim = j.find('limit')
        joints.append(dict(name=j.get('name'), type=j.get('type'), parent=j.find('parent').get('link'),
                           upper=float(lim.get('upper')) if lim is not None and lim.get('upper') else None,
                           lower=float(lim.get('lower')) if lim is not None and lim.get('lower') else None,
                           child=j.find('child').get('link'), origin=parse_origin(j),
                           axis=[float(v) for v in ax.get('xyz').split()] if ax is not None else [1, 0, 0]))
    return links, joints


def link_poses(joints, q):
    """World (base_footprint) transform of every link for joint values ``q`` (dict, missing = 0)."""
    poses = {'base_footprint': np.eye(4)}
    pending = list(joints)
    while pending:
        progress = False
        for j in list(pending):
            if j['parent'] in poses:
                T = poses[j['parent']] @ j['origin']
                v = q.get(j['name'], 0.0)
                if j['type'] == 'prismatic':
                    T = T @ transform(np.asarray(j['axis']) * v, (0, 0, 0))
                elif j['type'] in ('revolute', 'continuous'):
                    T = T @ axis_angle(j['axis'], v)
                poses[j['child']] = T
                pending.remove(j)
                progress = True
        if not progress:
            raise ValueError('joint tree is not connected to base_footprint')
    return poses


def shape_points(geom):
    """Sample points on the surface of a box / cylinder / sphere, in the shape's own frame."""
    if geom.tag == 'box':
        sx, sy, sz = (float(v) / 2 for v in geom.get('size').split())
        return np.array([[x, y, z] for x in (-sx, sx) for y in (-sy, sy) for z in (-sz, sz)])
    if geom.tag == 'cylinder':
        r, h = float(geom.get('radius')), float(geom.get('length')) / 2
        a = np.linspace(0, 2 * math.pi, 24, endpoint=False)
        ring = np.stack([r * np.cos(a), r * np.sin(a)], 1)
        return np.vstack([np.c_[ring, np.full(len(a), z)] for z in (-h, h)])
    if geom.tag == 'sphere':
        r = float(geom.get('radius'))
        a = np.linspace(0, 2 * math.pi, 24, endpoint=False)
        return np.vstack([np.c_[r * np.cos(a), r * np.sin(a), np.zeros(len(a))],
                          np.c_[r * np.cos(a), np.zeros(len(a)), r * np.sin(a)]])
    return np.zeros((0, 3))          # meshes are not used in this robot


def robot_shapes(links, joints, q, kinds=('visual', 'collision')):
    """List of (link, kind, geom, T_world_shape, world points)."""
    poses = link_poses(joints, q)
    out = []
    for name, shapes in links.items():
        for kind, T_local, geom in shapes:
            if kind not in kinds or name not in poses:
                continue
            T = poses[name] @ T_local
            P = shape_points(geom)
            W = (T[:3, :3] @ P.T).T + T[:3, 3]
            out.append((name, kind, geom, T, W))
    return out


def extents(shapes):
    pts = np.vstack([s[4] for s in shapes])
    return pts[:, 0].min(), pts[:, 0].max(), pts[:, 1].min(), pts[:, 1].max(), pts[:, 2].max()


def net_centre(links, joints, q):
    """(x, z) of the net's centre plate (the gate_link origin) for joint values ``q``."""
    T = link_poses(joints, q)['gate_link']
    return T[0, 3], T[2, 3]


def cage_pose(obj, links, joints, clearance=0.012, plate_t=0.012):
    """Joint values that put the net's centre plate just in front of ``obj`` at its hold height."""
    kind, r, h = OBJECTS[obj]
    hold_z = 0.30 if obj == 'large_sphere' else 0.16          # big sphere's equator / across both small ones
    x0, z0 = net_centre(links, joints, {})
    reach = seat_x(r) + r + clearance + plate_t / 2 - x0
    q = {'boom_1_joint': reach / 2, 'boom_2_joint': reach / 2, 'gate_joint': z0 - hold_z}
    if obj == 'large_sphere':                                  # side web wings closed round it (v8)
        try:
            import os
            import sys
            sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
            from bay_pusher.cage_geometry import wing_joints
            (q['wing_left_joint'], q['wing_right_joint'],
             q['wing_tip_left_joint'], q['wing_tip_right_joint']) = wing_joints('closed')
        except ImportError:
            pass
    return q


def net_gap(obj, links, joints, q, link_names=('gate_link',)):
    """Smallest distance between the object (seated in the V) and the plates of ``link_names`` (< 0 = overlap)."""
    kind, r, h = OBJECTS[obj]
    c = np.array([seat_x(r), 0.0, r if kind == 'sphere' else h / 2])
    poses = link_poses(joints, q)
    best = 9.0
    for name, (kind_, T_local, geom) in [(n, g) for n in link_names if n in links for g in links[n]]:
        if kind_ != 'collision':
            continue
        T = poses[name] @ T_local
        W = (T[:3, :3] @ dense_points(geom, 11).T).T + T[:3, 3]
        if kind == 'sphere':
            d = np.linalg.norm(W - c, axis=1) - r
        else:                                                   # upright cylinder: radial gap if within height
            radial = np.linalg.norm(W[:, :2] - c[:2], axis=1) - r
            above = np.maximum(W[:, 2] - h, 0) + np.maximum(-W[:, 2], 0)
            d = np.where(above > 0, np.hypot(np.maximum(radial, 0), above), radial)
        best = min(best, float(d.min()))
    return best


def dense_points(geom, n=7):
    """More surface points than shape_points (for distance checks)."""
    if geom.tag != 'box':
        return shape_points(geom)
    sx, sy, sz = (float(v) / 2 for v in geom.get('size').split())
    g = np.linspace(-1, 1, n)
    pts = []
    for a in g:
        for b in g:
            pts += [(sx, a * sy, b * sz), (-sx, a * sy, b * sz), (a * sx, sy, b * sz),
                    (a * sx, -sy, b * sz), (a * sx, b * sy, sz), (a * sx, b * sy, -sz)]
    return np.array(pts)


def push_gaps(links, joints, radius=0.30):
    """Smallest gap between the large sphere seated in the V and each robot link (stowed pose)."""
    c = np.array([seat_x(radius), 0.0, radius])
    poses = link_poses(joints, {})
    gaps = {}
    for name, shapes in links.items():
        for kind, T_local, geom in shapes:
            if kind != 'collision' or name not in poses:
                continue
            T = poses[name] @ T_local
            P = dense_points(geom)
            W = (T[:3, :3] @ P.T).T + T[:3, 3]
            gaps[name] = min(gaps.get(name, 9.0), float(np.min(np.linalg.norm(W - c, axis=1)) - radius))
    return gaps


def gate_box(shapes):
    """(x0, x1, y0, y1, z0, z1) of the gate plate collision box."""
    for name, kind, geom, T, W in shapes:
        if name == 'gate_link' and kind == 'collision':
            return W[:, 0].min(), W[:, 0].max(), W[:, 1].min(), W[:, 1].max(), W[:, 2].min(), W[:, 2].max()
    raise ValueError('gate_link has no collision box')


def object_gap(obj, box):
    """Smallest distance between the object (seated in the V) and an axis-aligned box (<0 = overlap)."""
    kind, r, h = OBJECTS[obj]
    c = np.array([seat_x(r), 0.0, r if kind == 'sphere' else h / 2])
    lo, hi = np.array(box[0::2]), np.array(box[1::2])
    if kind == 'sphere':
        d = np.linalg.norm(np.maximum(0, np.maximum(lo - c, c - hi)))
        return d - r
    dxy = np.linalg.norm(np.maximum(0, np.maximum(lo[:2] - c[:2], c[:2] - hi[:2])))
    dz = max(0.0, lo[2] - h, -hi[2])
    return math.hypot(max(dxy - r, 0.0), dz) if dz > 0 else dxy - r


# ---------------------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('urdf')
    ap.add_argument('--draw', help='save a top + side view PNG here')
    a = ap.parse_args()
    links, joints = load(a.urdf)
    ok = True

    print('Moving joints:', ', '.join(f"{j['name']} ({j['type']})" for j in joints if j['type'] != 'fixed'))
    stowed = robot_shapes(links, joints, {})
    x0, x1, y0, y1, ztop = extents(stowed)
    fits = x0 >= -PAD / 2 and x1 <= PAD / 2 and y0 >= -PAD / 2 and y1 <= PAD / 2
    ok &= fits
    print(f'\nSTOWED footprint: x {x0:+.3f} .. {x1:+.3f}  ({x1 - x0:.3f} m)   y {y0:+.3f} .. {y1:+.3f}  '
          f'({y1 - y0:.3f} m)   height {ztop:.2f} m')
    print(f'  margin to the 0.5 m pad edges: front {PAD / 2 - x1:.3f}  back {x0 + PAD / 2:.3f}  '
          f'left {PAD / 2 - y1:.3f}  right {y0 + PAD / 2:.3f}   -> {"PASS" if fits else "FAIL"}')

    limits = {j['name']: (j.get('lower') or 0.0, j['upper']) for j in joints if j.get('upper') is not None}
    print('\nCAGE poses (net raised must clear the object, net lowered must sit round it without touching):')
    for obj in OBJECTS:
        q = cage_pose(obj, links, joints)
        q_up = dict(q, gate_joint=0.0)
        g_dn = net_gap(obj, links, joints, q)
        g_up = net_gap(obj, links, joints, q_up)
        ex = extents(robot_shapes(links, joints, q))
        within = all(limits.get(n, (-9, 9))[0] - 1e-9 <= v <= limits.get(n, (-9, 9))[1] + 1e-9 for n, v in q.items())
        good = g_up > 0.02 and 0.0 < g_dn < 0.03 and within
        if 'wing_left_joint' in q:                              # side web wings: round it, not touching
            g_w = net_gap(obj, links, joints, q, ('wing_left_link', 'wing_right_link'))
            good &= 0.0 < g_w < 0.02
            print(f'  {"":13s} side web wings closed: gap {g_w:+.3f}')
            g_t = net_gap(obj, links, joints, q, ('wing_tip_left_link', 'wing_tip_right_link'))
            good &= 0.0 < g_t < 0.02
            print(f'  {"":13s} wing tips round the front: gap {g_t:+.3f}')
        ok &= good
        print(f'  {obj:13s} seat x {seat_x(OBJECTS[obj][1]):.3f}  boom reach {q["boom_1_joint"] * 2:.3f}  '
              f'gate drop {q["gate_joint"]:.3f}  | gap raised {g_up:+.3f}  lowered {g_dn:+.3f}  '
              f'| robot reaches x {ex[1]:.2f}  -> {"PASS" if good else "FAIL"}')

    if a.draw:
        draw(links, joints, a.draw)
        print(f'\nsaved {a.draw}')
    print('\nRESULT:', 'PASS' if ok else 'FAIL')
    return 0 if ok else 1


def convex_hull(P):
    """Outline of a 2-D point set (Andrew's monotone chain), so no scipy is needed."""
    pts = sorted(set(map(tuple, np.round(P, 6))))
    if len(pts) < 3:
        return np.array(pts)

    def half(seq):
        h = []
        for p in seq:
            while len(h) >= 2 and ((h[-1][0] - h[-2][0]) * (p[1] - h[-2][1]) -
                                   (h[-1][1] - h[-2][1]) * (p[0] - h[-2][0])) <= 0:
                h.pop()
            h.append(p)
        return h
    lower, upper = half(pts), half(reversed(pts))
    return np.array(lower[:-1] + upper[:-1])


def draw(links, joints, path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle, Rectangle

    fig, axes = plt.subplots(2, 2, figsize=(11, 9))
    cases = [('Stowed (spawn)', {}, None),
             ('Caging the large sphere', cage_pose('large_sphere', links, joints), 'large_sphere')]
    for col, (title, q, obj) in enumerate(cases):
        top, side = axes[0, col], axes[1, col]
        shapes = robot_shapes(links, joints, q, ('collision',))
        for name, kind, geom, T, W in shapes:
            for ax, (i, j) in ((top, (0, 1)), (side, (0, 2))):
                P = W[:, [i, j]]
                hull = convex_hull(P)
                c = '#b3121a' if name in ('mast_link', 'boom_1_link') else \
                    '#1f3aa6' if name == 'chassis_link' else '#222222'
                ax.fill(hull[:, 0], hull[:, 1], color=c, alpha=0.75, lw=0)
        if obj:
            kind, r, h = OBJECTS[obj]
            sx = seat_x(r)
            top.add_patch(Circle((sx, 0), r, fill=False, ec='#2b6cff' if obj == 'large_sphere' else 'red', lw=2))
            side.add_patch(Circle((sx, r), r, fill=False, ec='#2b6cff' if obj == 'large_sphere' else 'red', lw=2)
                           if kind == 'sphere' else
                           Rectangle((sx - r, 0), 2 * r, h, fill=False, ec='green', lw=2))
        top.add_patch(Rectangle((-PAD / 2, -PAD / 2), PAD, PAD, fill=False, ec='#7aa7ff', lw=1.5, ls='--'))
        side.axhline(0, color='grey', lw=1)
        top.set_title(f'{title} - top view'); side.set_title(f'{title} - side view')
        for ax in (top, side):
            ax.set_aspect('equal'); ax.grid(alpha=0.3); ax.set_xlim(-0.35, 0.95)
        top.set_ylim(-0.45, 0.45); side.set_ylim(-0.02, 1.0)
        top.set_xlabel('x forward (m)'); top.set_ylabel('y left (m)')
        side.set_xlabel('x forward (m)'); side.set_ylabel('z up (m)')
    axes[0, 0].text(-0.24, -0.29, 'dashed = 0.5 m start pad', color='#4a7bd6', fontsize=9)
    fig.tight_layout()
    fig.savefig(path, dpi=110)


if __name__ == '__main__':
    sys.exit(main())
