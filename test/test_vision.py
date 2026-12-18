"""Vision tests with synthetic camera images (no ROS, no Gazebo).

Each test draws an object where the real camera would see it (projected with the same camera model),
then checks that detect() finds it at the right place.
"""
import math

import cv2
import numpy as np
import pytest

from bay_pusher.vision import CameraModel, detect

CAM = CameraModel()
BGR = {'large_sphere': (230, 77, 26), 'small_sphere': (26, 26, 230), 'cylinder': (51, 179, 26),
       'bay_strip': (0, 204, 255)}           # the world's colours (rgb in the SDF) as BGR


def blank():
    img = np.full((CAM.height, CAM.width, 3), 235, np.uint8)     # light floor
    img[:150] = (200, 200, 200)                                    # grey wall band at the top
    return img


def draw_sphere(img, name, centre, radius):
    """Silhouette of a sphere: project many surface points and fill their outline."""
    pts = []
    for a in np.linspace(0, 2 * math.pi, 48, endpoint=False):
        for b in np.linspace(-math.pi / 2, math.pi / 2, 24):
            p = np.array(centre) + radius * np.array([math.cos(b) * math.cos(a), math.cos(b) * math.sin(a),
                                                       math.sin(b)])
            uv = CAM.project(p)
            if uv:
                pts.append(uv)
    hull = cv2.convexHull(np.array(pts, np.float32)).astype(np.int32)
    cv2.fillConvexPoly(img, hull, BGR[name])


def draw_cylinder(img, centre_xy, radius=0.10, height=0.40):
    pts = []
    for a in np.linspace(0, 2 * math.pi, 48, endpoint=False):
        for z in (0.0, height):
            uv = CAM.project((centre_xy[0] + radius * math.cos(a), centre_xy[1] + radius * math.sin(a), z))
            if uv:
                pts.append(uv)
    hull = cv2.convexHull(np.array(pts, np.float32)).astype(np.int32)
    cv2.fillConvexPoly(img, hull, BGR['cylinder'])


def draw_strip(img, centre_xy, length=1.0, depth=0.1, yaw=math.pi / 2):
    c, s = math.cos(yaw), math.sin(yaw)
    corners = []
    for dl, dd in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
        x = centre_xy[0] + dl * length / 2 * c - dd * depth / 2 * s
        y = centre_xy[1] + dl * length / 2 * s + dd * depth / 2 * c
        corners.append(CAM.project((x, y, 0.0)))
    cv2.fillConvexPoly(img, np.array(corners, np.float32).astype(np.int32), BGR['bay_strip'])


@pytest.mark.parametrize('x, y', [(1.5, 0.0), (2.5, 0.6), (3.0, -0.8), (1.0, 0.3)])
def test_large_sphere_position(x, y):
    img = blank()
    draw_sphere(img, 'large_sphere', (x, y, 0.30), 0.30)
    d = detect(img, CAM)['large_sphere']
    assert d.x == pytest.approx(x, abs=0.06 * x) and d.y == pytest.approx(y, abs=0.05)
    assert d.bearing == pytest.approx(math.atan2(y, x), abs=0.03)


@pytest.mark.parametrize('x, y', [(1.0, 0.0), (2.0, -0.3), (0.8, 0.2)])
def test_small_sphere_position(x, y):
    img = blank()
    draw_sphere(img, 'small_sphere', (x, y, 0.10), 0.10)
    d = detect(img, CAM)['small_sphere']
    assert d.x == pytest.approx(x, abs=0.06 * x) and d.y == pytest.approx(y, abs=0.05)


def test_cylinder_position():
    img = blank()
    draw_cylinder(img, (1.6, 0.4))
    d = detect(img, CAM)['cylinder']
    assert d.x == pytest.approx(1.6, abs=0.12) and d.y == pytest.approx(0.4, abs=0.06)


def test_strip_on_the_floor_and_its_direction():
    img = blank()
    draw_strip(img, (2.5, 0.2))               # across the robot's path, 2.5 m ahead
    d = detect(img, CAM)['bay_strip']
    assert d.x == pytest.approx(2.5, abs=0.08) and d.y == pytest.approx(0.2, abs=0.06)
    # long axis points left-right (yaw +-90 deg)
    assert abs(math.cos(d.yaw)) < 0.15


def test_several_objects_at_once_and_nothing_on_an_empty_floor():
    img = blank()
    assert detect(img, CAM) == {}
    draw_sphere(img, 'large_sphere', (2.0, -0.5, 0.30), 0.30)
    draw_sphere(img, 'small_sphere', (1.2, 0.5, 0.10), 0.10)
    found = detect(img, CAM)
    assert set(found) == {'large_sphere', 'small_sphere'}


def test_robot_own_black_and_white_parts_are_ignored():
    img = blank()
    cv2.rectangle(img, (200, 400), (440, 479), (15, 15, 15), -1)     # black cradle at the bottom
    cv2.line(img, (200, 420), (440, 420), (245, 245, 245), 3)        # white web strand
    assert detect(img, CAM) == {}


def test_a_tall_pillar_of_the_wrong_size_is_not_taken_for_the_cylinder():
    img = blank()
    pts = []
    for a in np.linspace(0, 2 * math.pi, 48, endpoint=False):     # 1 m tall, 0.2 m radius pillar, 2 m ahead
        for z in (0.0, 1.0):
            uv = CAM.project((2.0 + 0.2 * math.cos(a), 0.3 + 0.2 * math.sin(a), z))
            if uv:
                pts.append(uv)
    hull = cv2.convexHull(np.array(pts, np.float32)).astype(np.int32)
    cv2.fillConvexPoly(img, hull, BGR['cylinder'])                  # even if it looked green
    d = detect(img, CAM).get('cylinder')
    assert d is None or not d.reliable              # object_detector only publishes reliable detections


def test_a_green_blob_that_is_too_flat_is_not_the_cylinder():
    img = blank()
    cv2.rectangle(img, (250, 300), (400, 330), BGR['cylinder'], -1)  # wide, flat
    assert 'cylinder' not in detect(img, CAM)


def test_caged_objects_are_seen_in_the_cage_spot():
    from bay_pusher.vision import find_blobs, in_cage
    img = blank()
    draw_sphere(img, 'small_sphere', (0.247, 0.0, 0.10), 0.10)      # sitting in the V
    assert in_cage(find_blobs(img), CAM) == ['small_sphere']
    img = blank()
    draw_sphere(img, 'small_sphere', (1.5, 0.6, 0.10), 0.10)        # somewhere else: the cage is empty
    assert in_cage(find_blobs(img), CAM) == []


@pytest.mark.parametrize('name, centre, radius', [('small_sphere', (2.0, -0.4, 0.10), 0.10),
                                                  ('large_sphere', (4.0, -0.6, 0.30), 0.30),
                                                  ('small_sphere', (5.0, 0.0, 0.10), 0.10)])
def test_lite_camera_320x240_still_finds_objects(name, centre, radius):
    """camera_lite:=true halves the image: the minimum blob size scales with it, positions stay good."""
    img = blank()
    draw_sphere(img, name, centre, radius)
    small = cv2.resize(img, (320, 240), interpolation=cv2.INTER_AREA)
    d = detect(small, CameraModel(width=320, height=240))[name]
    assert math.hypot(d.x - centre[0], d.y - centre[1]) < 0.06 * centre[0]


@pytest.mark.parametrize('name, spot', [('small_sphere', (0.247, 0.0, 0.10)), ('large_sphere', (0.465, 0.0, 0.30))])
def test_caged_object_is_seen_in_the_cage_with_both_cameras(name, spot):
    """The RViz "in the cage" marker and the cargo check use this - also with camera_lite (320x240)."""
    from bay_pusher.vision import find_blobs, in_cage
    img = blank()
    draw_sphere(img, name, spot, spot[2])
    assert in_cage(find_blobs(img), CAM) == [name]
    small = cv2.resize(img, (320, 240), interpolation=cv2.INTER_AREA)
    assert in_cage(find_blobs(small), CameraModel(width=320, height=240)) == [name]
