#!/usr/bin/env python3
"""Lens and hand-eye calibration of the IMX708 on the FR5, from capture_calib.py views.

1. Lens: ChArUco corners of all views -> cv2.calibrateCamera. Two distortion
   models (standard: k1 k2 p1 p2 k3; rational: + k4 k5 k6) are compared on
   held-out views (every 5th view). The rational one is used only if it is at
   least 10 % better there and does not fold over inside the image (its extra
   coefficients are free where no corners were seen). Views with a reprojection error above 3x the median are dropped once.
2. Hand-eye (camera on the flange, board fixed on the table): board pose per
   view (solvePnP) and flange pose from the arm -> cv2.calibrateHandEye with
   five methods and two readings of the arm's rx, ry, rz. The combination whose
   board poses in the base frame agree best is kept, then refined together
   with the board pose by least squares on the corner reprojection error.
3. Check: for every view, the board corners predicted from the arm pose alone
   (base -> flange -> camera) against the detected corners, in pixels and in
   mm on the board plane. The hold-out check refines without every 5th view
   and measures on those views only.

Writes <out-dir>/camera_imx708_<w>x<h>.json and <out-dir>/hand_eye_fr5.json,
and <views>/undistorted_<first view>.jpg for a visual check.

    python3 calibrate_camera.py ~/calib --out-dir ../config
"""
import argparse
import datetime
import glob
import json
import math
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from capture_calib import add_board_args, detect, make_board, make_detector  # noqa: E402

MIN_CORNERS = 8
HOLDOUT_EVERY = 5
RATIONAL_GAIN = 0.9     # rational model only if its held-out error is 10 % lower
MODELS = {"standard": 0, "rational": cv2.CALIB_RATIONAL_MODEL}
METHODS = {"Tsai": cv2.CALIB_HAND_EYE_TSAI, "Park": cv2.CALIB_HAND_EYE_PARK,
           "Horaud": cv2.CALIB_HAND_EYE_HORAUD, "Andreff": cv2.CALIB_HAND_EYE_ANDREFF,
           "Daniilidis": cv2.CALIB_HAND_EYE_DANIILIDIS}
CRIT = (cv2.TERM_CRITERIA_COUNT + cv2.TERM_CRITERIA_EPS, 200, 1e-10)


# ---- rotations -----------------------------------------------------------------------

def rot(axis, deg):
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    return {"x": np.array([[1, 0, 0], [0, c, -s], [0, s, c]]),
            "y": np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]]),
            "z": np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])}[axis]


# Two readings of the arm's [rx, ry, rz]; the data decide which one is right.
EULER = {
    "rpy, R = Rz(rz) Ry(ry) Rx(rx)": lambda rx, ry, rz: rot("z", rz) @ rot("y", ry) @ rot("x", rx),
    "xyz, R = Rx(rx) Ry(ry) Rz(rz)": lambda rx, ry, rz: rot("x", rx) @ rot("y", ry) @ rot("z", rz),
}


def to_euler(R, convention):
    """Inverse of EULER[convention], in degrees (away from gimbal lock)."""
    if convention.startswith("rpy"):
        rx = math.atan2(R[2, 1], R[2, 2])
        ry = math.atan2(-R[2, 0], math.hypot(R[0, 0], R[1, 0]))
        rz = math.atan2(R[1, 0], R[0, 0])
    else:
        rx = math.atan2(-R[1, 2], R[2, 2])
        ry = math.atan2(R[0, 2], math.hypot(R[0, 0], R[0, 1]))
        rz = math.atan2(-R[0, 1], R[0, 0])
    return [math.degrees(v) for v in (rx, ry, rz)]


def T_from(R, t):
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, np.ravel(t)
    return T


def T_pose(p, convention):
    return T_from(EULER[convention](*p[3:]), p[:3])


def T_rvec(rvec, tvec):
    return T_from(cv2.Rodrigues(np.asarray(rvec, float).reshape(3))[0], tvec)


def rvec_of(T):
    return cv2.Rodrigues(T[:3, :3])[0].ravel()


def angle_deg(R):
    return math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(R) - 1) / 2))))


def mean_T(Ts):
    """Mean pose: mean translation, rotation = SO(3) projection of the mean matrix."""
    U, _, Vt = np.linalg.svd(sum(T[:3, :3] for T in Ts))
    R = U @ Vt
    if np.linalg.det(R) < 0:
        R = U @ np.diag([1, 1, -1]) @ Vt
    return T_from(R, np.mean([T[:3, 3] for T in Ts], axis=0))


def spread(Ts):
    """RMS translation (mm) and rotation (deg) deviation from the mean pose."""
    M = mean_T(Ts)
    dt = [np.linalg.norm(T[:3, 3] - M[:3, 3]) for T in Ts]
    dr = [angle_deg(M[:3, :3].T @ T[:3, :3]) for T in Ts]
    return math.sqrt(np.mean(np.square(dt))), math.sqrt(np.mean(np.square(dr))), M


# ---- views -------------------------------------------------------------------------

def load_views(folder, prefix, board, detector):
    views = []
    for path in sorted(glob.glob(os.path.join(folder, prefix + "_*.jpg"))):
        name = os.path.splitext(os.path.basename(path))[0]
        meta_path = os.path.splitext(path)[0] + ".json"
        meta = json.load(open(meta_path)) if os.path.exists(meta_path) else {}
        gray = cv2.imread(path, cv2.IMREAD_GRAYSCALE)
        corners, ids = detect(detector, gray)
        if ids is None or len(ids) < MIN_CORNERS:
            print(f"  {name}: {0 if ids is None else len(ids)} corners, skipped")
            continue
        obj, img = board.matchImagePoints(corners, ids)
        arm = meta.get("arm_after")
        # (N, 1, 3) and (N, 1, 2) like projectPoints; OpenCV 5 returns (N, 3) and (N, 2)
        views.append({"name": name, "obj": obj.reshape(-1, 1, 3).astype(np.float32),
                      "img": img.reshape(-1, 1, 2).astype(np.float32),
                      "size": gray.shape[::-1], "flange": arm["flange_pose"] if arm else None})
    return views


def reproj_rms(v, K, dist, rvec, tvec):
    p, _ = cv2.projectPoints(v["obj"], rvec, tvec, K, dist)
    return math.sqrt(np.mean(np.sum((p - v["img"]).reshape(-1, 2) ** 2, axis=1)))


def calibrate(views, size, flags):
    rms, K, dist, rvecs, tvecs, std_in, _, per_view = cv2.calibrateCameraExtended(
        [v["obj"] for v in views], [v["img"] for v in views], size, None, None,
        flags=flags, criteria=CRIT)
    return rms, K, dist, rvecs, tvecs, std_in.ravel(), per_view.ravel()


def holdout_rms(views, size, flags):
    train = [v for i, v in enumerate(views) if i % HOLDOUT_EVERY != HOLDOUT_EVERY - 1]
    test = [v for i, v in enumerate(views) if i % HOLDOUT_EVERY == HOLDOUT_EVERY - 1]
    rms, K, dist, *_ = calibrate(train, size, flags)
    errs = []
    for v in test:
        ok, rvec, tvec = cv2.solvePnP(v["obj"], v["img"], K, dist)
        errs.append(reproj_rms(v, K, dist, rvec, tvec))
    return rms, float(np.mean(errs)) if errs else float("nan")


def edge_points(size):
    w, h = size
    return np.array([[x, y] for x in (0, w / 2, w - 1) for y in (0, h / 2, h - 1)
                     if (x, y) != (w / 2, h / 2)], np.float32).reshape(-1, 1, 2)


def border_fold_px(K, dist, size, samples=400):
    """Check that the lens model maps rays to pixels one to one up to the image
    border: along the ray towards each image corner and edge midpoint, the pixel
    must move steadily outwards. Returns 0 if so, else the pixel radius where
    the mapping turns back (the rational model can fold where no corners were
    seen, and then shows ghost lines in an undistorted image)."""
    c = np.array([K[0, 2], K[1, 2]])
    for p in edge_points(size).reshape(-1, 2):
        ray = cv2.undistortPoints(p.reshape(1, 1, 2), K, dist, criteria=CRIT).ravel()
        r = np.linspace(0, 1, samples)[:, None] * ray
        pix, _ = cv2.projectPoints(np.c_[r, np.ones(samples)].reshape(-1, 1, 3),
                                   np.zeros(3), np.zeros(3), K, dist)
        rad = np.linalg.norm(pix.reshape(-1, 2) - c, axis=1)
        steps = np.diff(rad)
        if (steps <= 0).any() or abs(rad[-1] - np.linalg.norm(p - c)) > 1.0:
            return float(rad[np.argmax(steps <= 0)] if (steps <= 0).any() else rad[-1])
    return 0.0


def coverage(views, size, rows=4, cols=6):
    pts = np.concatenate([v["img"].reshape(-1, 2) for v in views])
    H, _, _ = np.histogram2d(pts[:, 1], pts[:, 0], bins=[rows, cols],
                             range=[[0, size[1]], [0, size[0]]])
    return H.astype(int)


def fov_deg(K, dist, size):
    w, h = size
    pts = np.array([[[0, h / 2]], [[w - 1, h / 2]], [[w / 2, 0]], [[w / 2, h - 1]],
                    [[0, 0]], [[w - 1, h - 1]]], np.float32)
    n = cv2.undistortPoints(pts, K, dist, criteria=CRIT).reshape(-1, 2)
    ang = lambda a, b: math.degrees(math.acos(  # noqa: E731
        np.dot(a, b) / (np.linalg.norm(a) * np.linalg.norm(b))))
    r = [np.array([x, y, 1.0]) for x, y in n]
    return {"horizontal": ang(r[0], r[1]), "vertical": ang(r[2], r[3]),
            "diagonal": ang(r[4], r[5])}


# ---- hand-eye ----------------------------------------------------------------------

def board_poses(views, K, dist):
    for v in views:
        ok, rvec, tvec = cv2.solvePnP(v["obj"], v["img"], K, dist)
        v["T_cam_board"] = T_rvec(rvec, tvec)


def chain_errors(views, X, B, K, dist):
    """Per view: predicted board pose in the camera from the arm only,
    pixel RMS against the detections and mm errors on the board plane."""
    px, mm = [], []
    for v in views:
        T_cb = np.linalg.inv(v["T_base_flange"] @ X) @ B
        rvec, tvec = rvec_of(T_cb), T_cb[:3, 3]
        px.append(reproj_rms(v, K, dist, rvec, tvec))
        # detected pixel -> ray -> board plane of the predicted pose -> board xy
        rays = cv2.undistortPoints(v["img"], K, dist, criteria=CRIT).reshape(-1, 2)
        d = np.c_[rays, np.ones(len(rays))]
        n, t = T_cb[:3, 2], T_cb[:3, 3]
        s = (n @ t) / (d @ n)
        p_cam = d * s[:, None]
        p_board = (p_cam - t) @ T_cb[:3, :3]
        mm += list(np.linalg.norm(p_board[:, :2] - v["obj"].reshape(-1, 3)[:, :2], axis=1))
    return px, mm


def refine(views, X, B, K, dist, iters=50):
    """Levenberg-Marquardt on the pixel residuals of the whole chain
    base -> flange -> camera (X) -> board (B, in the base frame)."""
    def unpack(x):
        return T_rvec(x[0:3], x[3:6]), T_rvec(x[6:9], x[9:12])

    def residuals(x):
        Xc, Bc = unpack(x)
        out = []
        for v in views:
            T_cb = np.linalg.inv(v["T_base_flange"] @ Xc) @ Bc
            p, _ = cv2.projectPoints(v["obj"], rvec_of(T_cb), T_cb[:3, 3], K, dist)
            out.append((p - v["img"]).ravel())
        return np.concatenate(out)

    x = np.r_[rvec_of(X), X[:3, 3], rvec_of(B), B[:3, 3]]
    steps = np.r_[[1e-6] * 3, [1e-3] * 3, [1e-6] * 3, [1e-3] * 3]
    r = residuals(x)
    lam = 1e-3
    for _ in range(iters):
        J = np.empty((len(r), len(x)))
        for j in range(len(x)):
            dx = np.zeros_like(x)
            dx[j] = steps[j]
            J[:, j] = (residuals(x + dx) - r) / steps[j]
        A, g = J.T @ J, J.T @ r
        while True:
            delta = -np.linalg.solve(A + lam * np.diag(np.diag(A)), g)
            r_new = residuals(x + delta)
            if r_new @ r_new < r @ r:
                x, r, lam = x + delta, r_new, lam / 3
                break
            lam *= 4
            if lam > 1e8:
                return unpack(x)
        if np.abs(delta).max() < 1e-9:
            break
    return unpack(x)


def hand_eye(views, K, dist):
    board_poses(views, K, dist)
    R_tc = [v["T_cam_board"][:3, :3] for v in views]
    t_tc = [v["T_cam_board"][:3, 3] for v in views]
    results = []
    for conv in EULER:
        T_bf = [T_pose(v["flange"], conv) for v in views]
        for name, method in METHODS.items():
            R, t = cv2.calibrateHandEye([T[:3, :3] for T in T_bf], [T[:3, 3] for T in T_bf],
                                        R_tc, t_tc, method=method)
            X = T_from(R, t)
            if not np.all(np.isfinite(X)):      # a method can fail on inconsistent data
                continue
            dt, dr, B = spread([Tb @ X @ v["T_cam_board"] for Tb, v in zip(T_bf, views)])
            results.append({"euler": conv, "method": name, "X": X, "B": B,
                            "spread_mm": dt, "spread_deg": dr})
    results.sort(key=lambda r: r["spread_mm"] + r["spread_deg"])
    return results


# ---- main --------------------------------------------------------------------------

def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("views", help="folder with <prefix>_NN.jpg and .json from capture_calib.py")
    ap.add_argument("--prefix", default="c")
    ap.add_argument("--out-dir", default=os.path.join(os.path.dirname(
        os.path.dirname(os.path.abspath(__file__))), "config"))
    ap.add_argument("--model", choices=["auto"] + list(MODELS), default="auto")
    add_board_args(ap)
    args = ap.parse_args()

    board = make_board(args)
    detector = make_detector(board)
    views = load_views(args.views, args.prefix, board, detector)
    if len(views) < 8:
        sys.exit(f"only {len(views)} usable views, need at least 8")
    size = views[0]["size"]
    print(f"{len(views)} views, {sum(len(v['img']) for v in views)} corners, image {size[0]}x{size[1]}")
    cover = coverage(views, size)
    print("Corners per image cell (4 rows x 6 columns, top row first):")
    for row in cover:
        print("  " + " ".join(f"{c:4d}" for c in row))
    if (cover == 0).any():
        print(f"  {(cover == 0).sum()} empty cells: the lens model is extrapolated there")

    # 1. lens
    print("\nLens model (held-out = every %dth view, error after solvePnP):" % HOLDOUT_EVERY)
    scores = {}
    for name, flags in MODELS.items():
        rms, test = holdout_rms(views, size, flags)
        _, K_all, dist_all, *_ = calibrate(views, size, flags)
        fold = border_fold_px(K_all, dist_all, size)
        scores[name] = {"train_rms_px": rms, "holdout_rms_px": test, "folds_at_radius_px": fold}
        print(f"  {name:9s} train {rms:.3f} px, held-out {test:.3f} px"
              + (f", FOLDS {fold:.0f} px from the centre: not usable" if fold else ""))
    valid = [m for m in scores if not scores[m]["folds_at_radius_px"]] or list(scores)
    model = args.model
    if model == "auto":
        # the rational model has 3 more coefficients, which are free where no
        # corners were seen: take it only if it is clearly better on new views
        model = "standard"
        if "rational" in valid and scores["rational"]["holdout_rms_px"] \
                < RATIONAL_GAIN * scores["standard"]["holdout_rms_px"]:
            model = "rational"
    rms, K, dist, rvecs, tvecs, std_in, per_view = calibrate(views, size, MODELS[model])
    limit = max(3 * float(np.median(per_view)), 1.0)
    dropped = [v["name"] for v, e in zip(views, per_view) if e > limit]
    if dropped:
        print(f"  dropping views above {limit:.2f} px: {', '.join(dropped)}")
        views = [v for v, e in zip(views, per_view) if e <= limit]
        rms, K, dist, rvecs, tvecs, std_in, per_view = calibrate(views, size, MODELS[model])
    dist = dist.ravel()[:{"standard": 5, "rational": 8}[model]]
    fov = fov_deg(K, dist, size)
    print(f"  {model}: RMS {rms:.3f} px over {len(views)} views (worst view {per_view.max():.3f} px)")
    print(f"  fx {K[0, 0]:.1f} fy {K[1, 1]:.1f} cx {K[0, 2]:.1f} cy {K[1, 2]:.1f} "
          f"(std {std_in[0]:.2f} {std_in[1]:.2f} {std_in[2]:.2f} {std_in[3]:.2f})")
    print("  dist " + " ".join(f"{d:.5f}" for d in dist.ravel()))
    print("  field of view %.1f x %.1f deg (diagonal %.1f)" % (
        fov["horizontal"], fov["vertical"], fov["diagonal"]))

    first = cv2.imread(os.path.join(args.views, views[0]["name"] + ".jpg"))
    newK, _ = cv2.getOptimalNewCameraMatrix(K, dist, size, 0.0)
    und_path = os.path.join(args.views, "undistorted_" + views[0]["name"] + ".jpg")
    cv2.imwrite(und_path, cv2.undistort(first, K, dist, None, newK))

    os.makedirs(args.out_dir, exist_ok=True)
    today = datetime.date.today().isoformat()
    board_info = {"squares": args.board, "square_mm": args.square_mm,
                  "marker_mm": args.marker_mm, "dict": args.dict}
    cam = {"date": today, "camera": "IMX708 on RDK X5", "image_size": list(size),
           "model": model, "K": K.tolist(), "dist": dist.ravel().tolist(),
           "corner_coverage_4x6": cover.tolist(),
           "rms_px": rms, "std_fx_fy_cx_cy": std_in[:4].tolist(), "fov_deg": fov,
           "models_compared": scores, "views_used": len(views), "views_dropped": dropped,
           "board": board_info}
    cam_path = os.path.join(args.out_dir, "camera_imx708_%dx%d.json" % size)
    json.dump(cam, open(cam_path, "w"), indent=1)
    print(f"  -> {cam_path}\n  -> {und_path}")

    # 2. hand-eye
    he_views = [v for v in views if v["flange"] is not None]
    if len(he_views) < 5:
        print("\nFewer than 5 views with arm poses: no hand-eye calibration.")
        return 0
    print(f"\nHand-eye from {len(he_views)} views (board pose spread in the base frame):")
    results = hand_eye(he_views, K, dist)
    for r in results:
        print(f"  {r['euler']:30s} {r['method']:10s} {r['spread_mm']:7.2f} mm {r['spread_deg']:6.2f} deg")
    best = results[0]
    conv = best["euler"]
    for v in he_views:
        v["T_base_flange"] = T_pose(v["flange"], conv)
    px0, mm0 = chain_errors(he_views, best["X"], best["B"], K, dist)
    X, B = refine(he_views, best["X"], best["B"], K, dist)
    px, mm = chain_errors(he_views, X, B, K, dist)
    print(f"  best: {best['method']}, arm angles read as {conv}")
    print(f"  arm-only prediction of the board corners, all views:")
    print(f"    before refinement {np.mean(px0):.2f} px, {np.mean(mm0):.2f} mm mean, {np.max(mm0):.2f} mm max")
    print(f"    after refinement  {np.mean(px):.2f} px, {np.mean(mm):.2f} mm mean, {np.max(mm):.2f} mm max")

    train = [v for i, v in enumerate(he_views) if i % HOLDOUT_EVERY != HOLDOUT_EVERY - 1]
    test = [v for i, v in enumerate(he_views) if i % HOLDOUT_EVERY == HOLDOUT_EVERY - 1]
    hold = None
    if len(train) >= 5 and test:
        Xh, Bh = refine(train, best["X"], best["B"], K, dist)
        hpx, hmm = chain_errors(test, Xh, Bh, K, dist)
        hold = {"views": [v["name"] for v in test], "px_mean": float(np.mean(hpx)),
                "mm_mean": float(np.mean(hmm)), "mm_max": float(np.max(hmm))}
        print(f"    held-out views    {hold['px_mean']:.2f} px, {hold['mm_mean']:.2f} mm mean, "
              f"{hold['mm_max']:.2f} mm max ({len(test)} views not used for the fit)")

    worst = sorted(zip(chain_errors(he_views, X, B, K, dist)[0], [v["name"] for v in he_views]))[-3:]
    print("  worst views: " + ", ".join(f"{n} {e:.2f} px" for e, n in reversed(worst)))
    cam_axis = X[:3, 2]
    tilt = math.degrees(math.acos(min(1.0, abs(B[2, 2]))))  # board normal vs base z
    print(f"  camera in flange frame: t = {X[0, 3]:.1f}, {X[1, 3]:.1f}, {X[2, 3]:.1f} mm, "
          f"optical axis {cam_axis[0]:.3f}, {cam_axis[1]:.3f}, {cam_axis[2]:.3f}")
    print(f"  board origin in base frame: {B[0, 3]:.1f}, {B[1, 3]:.1f}, {B[2, 3]:.1f} mm, "
          f"board plane tilted {tilt:.2f} deg from horizontal")
    v0 = he_views[0]
    T_cb = np.linalg.inv(v0["T_base_flange"] @ X) @ B
    depth = float((T_cb[:3, 2] @ T_cb[:3, 3]))
    print(f"  {v0['name']}: camera {depth:.0f} mm above the board plane, "
          f"about {depth / K[0, 0]:.3f} mm per pixel at the image centre")

    he = {"date": today, "frame": "flange (tool 0), mm", "T_flange_camera": X.tolist(),
          "T_base_board": B.tolist(), "arm_euler": conv, "method": best["method"],
          "refined": True, "views_used": [v["name"] for v in he_views],
          "board_surface_z_mm": float(B[2, 3]), "board_tilt_deg": tilt,
          "check_all_views": {"px_mean": float(np.mean(px)), "mm_mean": float(np.mean(mm)),
                              "mm_max": float(np.max(mm))},
          "check_held_out": hold,
          "methods_compared": [{k: r[k] for k in ("euler", "method", "spread_mm", "spread_deg")}
                               for r in results],
          "camera_file": os.path.basename(cam_path), "board": board_info}
    he_path = os.path.join(args.out_dir, "hand_eye_fr5.json")
    json.dump(he, open(he_path, "w"), indent=1)
    print(f"  -> {he_path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
