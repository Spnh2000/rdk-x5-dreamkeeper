#!/usr/bin/env python3
"""Camera model of the IMX708 on the FR5: camera pixels <-> points in the arm's base frame.

Loads the lens and hand-eye calibration written by calibrate_camera.py
(config/camera_imx708_1920x1080.json, config/hand_eye_fr5.json). All lengths
in mm, arm poses as the FR5 reports them: [x, y, z, rx, ry, rz] in mm and
degrees, the flange pose (not the tool pose).

    cam = CameraModel("config")
    cam.to_plane(pixels, flange_pose, z)       # pixels -> points on the plane at height z
    cam.to_pixels(points, flange_pose)         # base-frame points -> pixels
    cam.footprint(outline, flange_pose, z_top, z_table)

footprint(): an object seen from above shows its top face and, away from the
image centre, the side that faces the centre, so its outline is wider than
the object. Projected onto the plane of its top (z_top), the top face lands in
the right place and the side spills towards the camera's nadir; projected
onto the table plane (z_table), the base lands in the right place and the top
spills outwards. For an upright object the two spills lie on opposite sides,
so the overlap of the two projections is the object's footprint.

Run directly for a self-test on a synthetic box.
"""
import json
import math
import os

import cv2
import numpy as np

CRIT = (cv2.TERM_CRITERIA_COUNT + cv2.TERM_CRITERIA_EPS, 200, 1e-10)


def undistort_points(p, K, dist):
    """Pixels (N, 1, 2) -> normalised image points, iterated to convergence
    (the default 5 iterations are not enough at the edges of a 100 deg lens).
    OpenCV 4 has undistortPointsIter, OpenCV 5 a criteria argument."""
    if hasattr(cv2, "undistortPointsIter"):
        return cv2.undistortPointsIter(p, K, dist, None, None, CRIT)
    return cv2.undistortPoints(p, K, dist, criteria=CRIT)


def rot(axis, deg):
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    return {"x": np.array([[1, 0, 0], [0, c, -s], [0, s, c]]),
            "y": np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]]),
            "z": np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])}[axis]


# Readings of the arm's [rx, ry, rz]. calibrate_camera.py tries both; the FR5
# uses the first (verified on the calibration data: 1 mm vs 167 mm spread).
EULER = {
    "rpy, R = Rz(rz) Ry(ry) Rx(rx)": lambda rx, ry, rz: rot("z", rz) @ rot("y", ry) @ rot("x", rx),
    "xyz, R = Rx(rx) Ry(ry) Rz(rz)": lambda rx, ry, rz: rot("x", rx) @ rot("y", ry) @ rot("z", rz),
}


def T_from(R, t):
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, np.ravel(t)
    return T


def T_pose(p, convention=next(iter(EULER))):
    return T_from(EULER[convention](*p[3:6]), p[:3])


class CameraModel:
    def __init__(self, calib_dir, hand_eye_file="hand_eye_fr5.json"):
        with open(os.path.join(calib_dir, hand_eye_file)) as f:
            he = json.load(f)
        with open(os.path.join(calib_dir, he["camera_file"])) as f:
            cam = json.load(f)
        self.K = np.array(cam["K"], float)
        self.dist = np.array(cam["dist"], float)
        self.size = tuple(cam["image_size"])
        self.X = np.array(he["T_flange_camera"], float)      # camera pose in the flange frame
        self.euler = he["arm_euler"]
        self.board_z = float(he["board_surface_z_mm"])
        self.accuracy = he.get("check_held_out") or he.get("check_all_views")

    def T_base_camera(self, flange_pose):
        return T_pose(flange_pose, self.euler) @ self.X

    def rays(self, pixels):
        """Pixels (N, 2) -> rays (N, 3) in the camera frame, z = 1."""
        p = np.asarray(pixels, np.float64).reshape(-1, 1, 2)
        n = undistort_points(p, self.K, self.dist).reshape(-1, 2)
        return np.c_[n, np.ones(len(n))]

    def to_plane(self, pixels, flange_pose, z):
        """Pixels -> points (N, 3) in the base frame on the horizontal plane at
        height z (mm). Rays that do not point down to the plane give NaN."""
        T = self.T_base_camera(flange_pose)
        d = self.rays(pixels) @ T[:3, :3].T
        o = T[:3, 3]
        with np.errstate(divide="ignore", invalid="ignore"):
            s = (z - o[2]) / d[:, 2]
        s[~(s > 0)] = np.nan
        return o + d * s[:, None]

    def to_pixels(self, points, flange_pose):
        """Base-frame points (N, 3) -> pixels (N, 2)."""
        T = np.linalg.inv(self.T_base_camera(flange_pose))
        rvec = cv2.Rodrigues(T[:3, :3])[0]
        p, _ = cv2.projectPoints(np.asarray(points, np.float64).reshape(-1, 1, 3),
                                 rvec, T[:3, 3], self.K, self.dist)
        return p.reshape(-1, 2)

    def camera_height(self, flange_pose, z):
        """Height of the camera above the plane at z."""
        return float(self.T_base_camera(flange_pose)[2, 3] - z)

    def mm_per_px(self, pixel, flange_pose, z):
        """Size of one pixel on the plane at z, at this pixel (mean of x and y)."""
        u, v = pixel
        p = self.to_plane([[u, v], [u + 1, v], [u, v + 1]], flange_pose, z)
        return float((np.linalg.norm(p[1] - p[0]) + np.linalg.norm(p[2] - p[0])) / 2)

    def footprint(self, outline, flange_pose, z_top, z_table, res=0.5, circle=True):
        """Footprint of an upright object in the base frame from its image
        outline (N, 2 pixels), its top height and the table height (mm).
        Returns None if the projections do not overlap, else a dict:
          centre [x, y]        centre of the minimum-area rectangle
          length, width        its sides (mm)
          yaw_deg              direction of the long side in the base frame, 0-180
          circle [x, y, r]     largest circle inside the footprint (mug body);
                               None with circle=False (saves a distance transform)
          area                 mm^2
          polygon              (N, 2) array, the footprint's outline (0.5 mm)
        """
        outline = np.asarray(outline, np.float64).reshape(-1, 2)
        if len(outline) < 3:
            return None
        top = self.to_plane(outline, flange_pose, z_top)[:, :2]
        base = self.to_plane(outline, flange_pose, z_table)[:, :2]
        if np.isnan(top).any() or np.isnan(base).any():
            return None
        lo = np.minimum(top.min(0), base.min(0)) - 2
        hi = np.maximum(top.max(0), base.max(0)) + 2
        w, h = (np.ceil((hi - lo) / res).astype(int) + 1).tolist()
        if w * h > 4_000_000:              # > 1 m x 1 m at 0.5 mm: not a table object
            return None
        a = np.zeros((h, w), np.uint8)
        b = np.zeros((h, w), np.uint8)
        cv2.fillPoly(a, [np.round((top - lo) / res).astype(np.int32)], 255)
        cv2.fillPoly(b, [np.round((base - lo) / res).astype(np.int32)], 255)
        both = cv2.bitwise_and(a, b)
        contours, _ = cv2.findContours(both, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return None
        c = max(contours, key=cv2.contourArea)
        area = cv2.contourArea(c) * res * res
        if area <= 0:
            return None
        rect = cv2.minAreaRect(c)
        box = cv2.boxPoints(rect) * res + lo
        e1, e2 = box[1] - box[0], box[2] - box[1]
        long_e = e1 if np.linalg.norm(e1) >= np.linalg.norm(e2) else e2
        circ = None
        if circle:
            mask = np.zeros_like(both)
            cv2.drawContours(mask, [c], -1, 255, -1)
            _, r, _, (cx, cy) = cv2.minMaxLoc(cv2.distanceTransform(mask, cv2.DIST_L2, 5))
            circ = [float(cx * res + lo[0]), float(cy * res + lo[1]), float(r * res)]
        return {"centre": (np.array(rect[0]) * res + lo).tolist(),
                "length": float(max(np.linalg.norm(e1), np.linalg.norm(e2))),
                "width": float(min(np.linalg.norm(e1), np.linalg.norm(e2))),
                "yaw_deg": float(math.degrees(math.atan2(long_e[1], long_e[0])) % 180.0),
                "circle": circ,
                "area": float(area),
                "polygon": cv2.approxPolyDP(c, 1.0, True).reshape(-1, 2) * res + lo}


def _self_test(calib_dir):
    """A 25 x 94 x 66 mm box standing on the table, seen from the calibration
    pose and from a pose 150 mm to the side: the footprint must come back."""
    cam = CameraModel(calib_dir)
    z_table = cam.board_z
    size, height, yaw = (94.0, 25.0), 66.0, 30.0
    for name, centre, pose in (
            ("below the camera", (-300.0, -120.0), [-235.8, -94.4, 365.9, -179.9, 0.5, 40.2]),
            ("150 mm off-centre", (-300.0, 30.0), [-235.8, -94.4, 365.9, -179.9, 0.5, 40.2]),
            ("camera tilted 20 deg", (-300.0, -50.0), [-235.8, -94.4, 365.9, 160.0, 0.5, 40.2])):
        R = rot("z", yaw)[:2, :2]
        corners = np.array([[sx * size[0] / 2, sy * size[1] / 2]
                            for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1))]) @ R.T + centre
        pts3 = np.array([[x, y, z] for z in (z_table, z_table + height) for x, y in corners])
        px = cam.to_pixels(pts3, pose)
        outline = cv2.convexHull(px.astype(np.float32)).reshape(-1, 2)
        naive = cam.footprint(outline, pose, z_table + height, z_table + height)
        fp = cam.footprint(outline, pose, z_table + height, z_table)
        print(f"{name:22s} footprint {fp['length']:.1f} x {fp['width']:.1f} mm, "
              f"yaw {fp['yaw_deg']:.1f} deg, centre off by "
              f"{np.linalg.norm(np.array(fp['centre']) - centre):.1f} mm "
              f"(top plane only: {naive['length']:.1f} x {naive['width']:.1f} mm)")


if __name__ == "__main__":
    here = os.path.dirname(os.path.abspath(__file__))
    _self_test(os.path.join(os.path.dirname(here), "config"))
