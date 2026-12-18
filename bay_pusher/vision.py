"""vision.py - find the coloured objects and the yellow bay strip in a camera image (pure Python + OpenCV).

No ROS in here, so it can be unit-tested with synthetic images (test/test_vision.py).

Pipeline for every frame
------------------------
1. Colour segmentation in HSV.  Each coursework item has one strong colour (assessment_bay README):
       large sphere  blue    small sphere  red    cylinder  green    bay strip  yellow
   Hue picks the colour, a high saturation threshold rejects the white floor, the grey walls, the
   light-blue start pad and the robot's own black/white parts.
2. The biggest blob of each colour is the object (there is only one of each).
3. Geometry with a pinhole camera model (focal length from the 80 deg field of view):
     * each pixel becomes a 3-D ray, rotated from the camera into the robot frame (base_footprint);
     * an OBJECT of known radius r that looks w pixels wide subtends an angle 2a between the rays through
       its left and right edges, so its centre is at distance r / sin(a) along the middle ray;
     * the STRIP lies on the floor, so each of its pixels is the point where its ray hits z = 0.
   This gives positions in metres in the robot frame (x forward, y left).
"""
import math
from dataclasses import dataclass

import cv2
import numpy as np

# HSV ranges (OpenCV: H 0..179, S and V 0..255).  Red wraps round 0, so it has two ranges.
COLOURS = {
    'large_sphere': [((100, 140, 40), (130, 255, 255))],                          # blue
    'small_sphere': [((0, 140, 40), (8, 255, 255)), ((172, 140, 40), (179, 255, 255))],  # red
    'cylinder': [((45, 120, 40), (85, 255, 255))],                                # green
    'bay_strip': [((18, 120, 80), (35, 255, 255))],                               # yellow
}
# Horizontal radius (m) of each object: what its apparent width is compared with
RADIUS = {'large_sphere': 0.30, 'small_sphere': 0.10, 'cylinder': 0.10}
# Sanity checks, so that only something the right SHAPE and SIZE counts (e.g. never a 1 m tall pillar):
#   height / width of the blob in the image, and the height of the object's centre above the floor that the
#   computed position implies (a wrong-sized object at the computed distance would float or sink)
ASPECT = {'large_sphere': (0.6, 1.6), 'small_sphere': (0.6, 1.6), 'cylinder': (1.2, 4.5)}
CENTRE_Z = {'large_sphere': 0.30, 'small_sphere': 0.10, 'cylinder': 0.20}
MIN_AREA = 60          # px at 640x480 (scaled with the image size): smaller blobs are noise or too far away


@dataclass
class Blob:
    name: str
    x: int             # bounding box (pixels)
    y: int
    w: int
    h: int
    area: float
    cu: float          # centroid (pixels)
    cv: float
    touches_edge: bool  # cut off by the image border: size-based range is unreliable
    contour: np.ndarray = None
    left: float = 0.0   # left / right edge of the blob ALONG ITS CENTROID ROW (pixels): the true width
    right: float = 0.0  # of a sphere or upright cylinder there, unlike the bounding box


@dataclass
class Detection:
    """An object or the strip in the robot frame (base_footprint), metres / radians."""
    name: str
    x: float
    y: float
    bearing: float     # angle to the left of straight ahead
    distance: float    # horizontal distance from the robot origin
    reliable: bool     # False if the blob touched the image edge
    yaw: float = 0.0   # strip only: direction of the strip's long axis


class CameraModel:
    """Pinhole camera mounted on the robot, pitched down by ``pitch`` rad."""

    def __init__(self, width=640, height=480, hfov=1.396, cam_xyz=(-0.13, 0.0, 0.52), pitch=0.40):
        self.width, self.height = width, height
        self.fx = self.fy = (width / 2.0) / math.tan(hfov / 2.0)
        self.cx, self.cy = width / 2.0, height / 2.0
        self.cam = np.array(cam_xyz, dtype=float)
        cp, sp = math.cos(pitch), math.sin(pitch)
        # optical frame (x right, y down, z forward) -> camera_link (x fwd, y left, z up) -> base (pitched)
        opt_to_link = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], dtype=float)
        link_to_base = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]], dtype=float)
        self.R = link_to_base @ opt_to_link

    def set_intrinsics(self, fx, fy, cx, cy):
        """Use the real calibration from /camera/camera_info when it is available."""
        self.fx, self.fy, self.cx, self.cy = fx, fy, cx, cy

    def ray(self, u, v):
        """Unit ray (robot frame) through pixel (u, v)."""
        d = self.R @ np.array([(u - self.cx) / self.fx, (v - self.cy) / self.fy, 1.0])
        return d / np.linalg.norm(d)

    def project(self, p):
        """Robot-frame point -> pixel (u, v), or None if it is behind the camera (used by the tests)."""
        d = self.R.T @ (np.asarray(p, float) - self.cam)
        if d[2] <= 1e-6:
            return None
        return self.cx + self.fx * d[0] / d[2], self.cy + self.fy * d[1] / d[2]

    def locate_object(self, blob, radius):
        """Centre of a round object of known ``radius`` from the angle between its edge rays."""
        row = blob.cv
        left, right = self.ray(blob.left, row), self.ray(blob.right + 1, row)
        half = 0.5 * math.acos(float(np.clip(left @ right, -1.0, 1.0)))
        if half < 1e-3:
            return None
        middle = (left + right) / np.linalg.norm(left + right)
        p = self.cam + middle * (radius / math.sin(half))
        return Detection(blob.name, float(p[0]), float(p[1]), math.atan2(p[1], p[0]),
                         math.hypot(p[0], p[1]), not blob.touches_edge)

    def locate_on_floor(self, blob):
        """Points of a floor marking: intersect each contour pixel's ray with the floor (z = 0)."""
        pts = []
        for u, v in blob.contour.reshape(-1, 2)[::2]:
            r = self.ray(float(u), float(v))
            if r[2] < -1e-3:                        # only rays that go down reach the floor
                t = -self.cam[2] / r[2]
                pts.append((self.cam + t * r)[:2])
        if len(pts) < 3:
            return None
        pts = np.array(pts)
        c = pts.mean(axis=0)
        # long axis of the strip (principal direction of its floor points)
        _, _, vt = np.linalg.svd(pts - c)
        yaw = math.atan2(vt[0][1], vt[0][0])
        return Detection(blob.name, float(c[0]), float(c[1]), math.atan2(c[1], c[0]),
                         float(np.hypot(*c)), not blob.touches_edge, yaw)


def find_blobs(bgr):
    """Biggest blob of each colour -> {name: Blob}."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    h, w = bgr.shape[:2]
    kernel = np.ones((3, 3), np.uint8)
    found = {}
    for name, ranges in COLOURS.items():
        mask = np.zeros((h, w), np.uint8)
        for lo, hi in ranges:
            mask |= cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)          # remove speckles
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        if not contours:
            continue
        c = max(contours, key=cv2.contourArea)
        area = cv2.contourArea(c)
        if area < MIN_AREA * (h * w) / (640.0 * 480.0):
            continue
        x, y, bw, bh = cv2.boundingRect(c)
        m = cv2.moments(c)
        cu, cv_ = (m['m10'] / m['m00'], m['m01'] / m['m00']) if m['m00'] else (x + bw / 2, y + bh / 2)
        edge = x <= 1 or y <= 1 or x + bw >= w - 1 or y + bh >= h - 1
        # width along the centroid row (the bounding box of a cylinder includes its wider near end)
        filled = np.zeros((h, w), np.uint8)
        cv2.drawContours(filled, [c], -1, 255, -1)
        cols = np.flatnonzero(filled[int(round(min(max(cv_, 0), h - 1)))])
        left, right = (float(cols[0]), float(cols[-1])) if cols.size else (float(x), float(x + bw - 1))
        found[name] = Blob(name, x, y, bw, bh, area, cu, cv_, edge, c, left, right)
    return found


def plausible(name, blob, camera):
    """Does this blob look like the real object?  (shape in the image, and size consistent with distance)"""
    if name == 'bay_strip' or blob.touches_edge:
        return True                          # cut-off blobs are already marked unreliable
    lo, hi = ASPECT[name]
    if not lo <= blob.h / max(blob.w, 1) <= hi:
        return False
    det = camera.locate_object(blob, RADIUS[name])
    if det is None:
        return False
    # height of the centre implied by the computed position, along the ray through the blob centre
    ray = camera.ray(blob.cu, blob.cv)
    t = math.hypot(det.x - camera.cam[0], det.y - camera.cam[1]) / max(math.hypot(ray[0], ray[1]), 1e-6)
    z = camera.cam[2] + t * ray[2]
    return abs(z - CENTRE_Z[name]) < 0.12


def detect(bgr, camera):
    """Everything visible in one frame -> {name: Detection} in the robot frame."""
    out = {}
    for name, blob in find_blobs(bgr).items():
        if not plausible(name, blob, camera):
            continue
        det = camera.locate_on_floor(blob) if name == 'bay_strip' else camera.locate_object(blob, RADIUS[name])
        if det is not None:
            out[name] = det
    return out


# Where a caged object sits (robot frame, centre of the object): used to check the cage is not empty
CAGE_SPOT = {'large_sphere': (0.465, 0.0, 0.30), 'small_sphere': (0.247, 0.0, 0.10), 'cylinder': (0.247, 0.0, 0.20)}


def in_cage(blobs, camera, margin=30):
    """Names of objects whose colour shows up exactly where a CAGED object would be in the image.

    The object at the front of the robot is cut off by the bottom of the image, so its size cannot be
    trusted - but its colour at the right place is enough to say "it is still there".
    """
    found = []
    margin = margin * camera.width / 640.0           # (pixels at 640 wide: scaled for camera_lite)
    for name, (x, y, z) in CAGE_SPOT.items():
        b = blobs.get(name)
        uv = camera.project((x, y, z))
        if b is None or uv is None:
            continue
        u, v = uv
        if b.x - margin <= u <= b.x + b.w + margin and b.y - margin <= v <= b.y + b.h + margin:
            found.append(name)
    return found


def draw_debug(bgr, blobs, detections):
    """Boxes and distances on a copy of the image (published for RViz / the video)."""
    img = bgr.copy()
    colours = {'large_sphere': (255, 80, 0), 'small_sphere': (0, 0, 255), 'cylinder': (0, 200, 0),
               'bay_strip': (0, 220, 255)}
    for name, b in blobs.items():
        col = colours[name]
        cv2.rectangle(img, (b.x, b.y), (b.x + b.w, b.y + b.h), col, 2)
        d = detections.get(name)
        label = name if d is None else f'{name} {d.distance:.2f}m {math.degrees(d.bearing):+.0f}deg'
        cv2.putText(img, label, (b.x, max(12, b.y - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, col, 1, cv2.LINE_AA)
    return img
