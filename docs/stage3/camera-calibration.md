# Camera calibration: lens and hand-eye

Date: 2026-12-11. Camera: IMX708 at 1920x1080 (the mode the sorter uses), on
the FR5 wrist. Results: [`config/camera_imx708_1920x1080.json`](../../config/camera_imx708_1920x1080.json)
and [`config/hand_eye_fr5.json`](../../config/hand_eye_fr5.json).

The sorter finds objects in pixels. To pick them, it needs to know where a
pixel is on the table, in the arm's base frame. That takes two calibrations:

- **lens** (intrinsics): focal length, image centre and distortion, so a
  pixel can be turned into a ray from the camera;
- **hand-eye**: where the camera sits on the flange, so the ray can be put
  into the base frame using the arm's flange pose.

## Board

ChArUco, 5 x 7 squares of 34 mm, 25.5 mm markers, dictionary 5x5 (ids 0-16),
OpenCV layout. The dictionary and marker size were read from a photo of the
board (all 17 markers found with `DICT_5X5_*`, markers 0.75 of a square). The
board lay fixed on the table for the whole session.

## Capture (`scripts/capture_calib.py`)

The operator moved the arm with the teach pendant to a new pose and let go.
The script saves a view when:

- the arm has stood still for 1 s;
- the pose is at least 20 mm or 5° away from every saved pose;
- at least 10 board corners are seen;
- the controller reports no error, and its state is up to date.

Per view, it saves the image and a JSON with the flange pose, tool pose and
joints, taken before and after the frame. A browser view shows the detected
corners, the corners of all saved views (blue: which image areas are still
empty) and the count.

The script only reads the arm state. It sends nothing to the arm, the
gripper or the controller.

Two things happened during the session:

- **The arm stopped with error [1, 149]**, shown on the pendant as a speed
  limit, from a fast manual move. The operator cleared it on the pendant.
- **The SDK's state stream in the capture script stopped updating at that
  alarm**: the script kept seeing the error, while a fresh connection showed
  none. Because of the error it saved nothing, so no view got a stale pose.
  The script now checks the controller clock in every state packet. If the
  clock stops for 0.5 s it does not save, and after 3 s it reconnects.

36 views were saved. Most were straight down or tilted up to 33°, with the
wrist turned between 34° and 48°. **All were at the same flange height**
(z ≈ 366 mm, camera about 333 mm above the board).

Corners per image cell (4 rows x 6 columns, top row first):

```
   0    1    3   11   20    7
   0    9   34   80   61   17
   0   49  105  143  123   27
   0    6   19   25   29    6
```

**The left sixth of the image has no corners.**

## Calibration (`scripts/calibrate_camera.py`)

1. **Lens**: `cv2.calibrateCamera` on the ChArUco corners. Two distortion
   models are fitted and tested on held-out views (every 5th view):
   - standard (k1, k2, p1, p2, k3): 0.423 px;
   - rational (+ k4, k5, k6): 0.411 px.

   The rational model has three more coefficients, which are free where no
   corners were seen. On the first 26 views, it bent back on itself inside
   the image: along the rays towards the left and right edges, the pixel
   stopped moving outwards 852 px from the centre. Its denominator
   (1 + k4 r² + k5 r⁴ + k6 r⁶) came close to zero there. That showed as
   ghost lines in the undistorted image. The script now rejects a
   model that folds, and takes the rational model only if it is at least
   10% better on held-out views. So the **standard** model is used.

   It was also the stable one. Between 26 and 36 views, its focal length
   moved by 0.5% (1027 -> 1032 px); the rational model's moved by 1.3%
   (1030 -> 1044 px).

2. **Hand-eye**: `cv2.calibrateHandEye` with all five methods (Tsai, Park,
   Horaud, Andreff, Daniilidis), each with two readings of the arm's rx, ry,
   rz. The best combination is kept: the one whose board poses in the base
   frame agree best. It is then refined together with the board pose. The
   refinement minimises the pixel error of the whole chain base -> flange
   -> camera -> board.

3. **Check**: for each view, the board corners are predicted from the arm
   pose alone and compared with the detected corners:
   - in pixels;
   - in mm on the board plane: the detected pixel's ray is intersected with
     the predicted board plane.

   A second check fits without every 5th view and measures only on those.

The script was tested on synthetic data with a known answer:
- camera position within 0.2-0.4 mm, angle within 0.07°;
- the correct Euler convention picked, whichever one generated the data.

## Results

Lens (1920x1080):

| | value |
|---|---|
| model | standard (5 coefficients) |
| fx, fy | 1032.2, 1033.6 px (std 2.5) |
| cx, cy | 949.6, 531.8 px (std 1.7, 1.3) |
| k1, k2, p1, p2, k3 | -0.2346, 0.0484, -0.0007, 0.0008, -0.0005 |
| reprojection error | 0.37 px over 36 views (worst view 0.54 px) |
| held-out views | 0.42 px |
| field of view | 102° x 59° (diagonal 113°) |

Arm angles: the FR5's [rx, ry, rz] are fixed-axis roll-pitch-yaw,
R = Rz(rz) · Ry(ry) · Rx(rx). With this reading the board poses agree to
1.1 mm; with the other one, to 167 mm.

Hand-eye:

| | value |
|---|---|
| camera position in the flange frame | x -75.8, y -75.9, z +34.4 mm |
| optical axis in the flange frame | (-0.036, -0.012, 0.999): 2.2° off the flange axis |
| camera rotated about the flange axis | about 45° |
| board surface in the base frame | z = -0.7 mm, 0.3° from level |

Accuracy: the board corners predicted from the arm pose alone, against the
detected corners:

| | pixels | mm on the board, mean | mm, worst corner |
|---|---:|---:|---:|
| all 36 views (after refinement) | 1.52 | 0.47 | 1.62 |
| 7 held-out views (not used for the fit) | 1.50 | **0.46** | **1.07** |

At the working height (camera about 333 mm above the table), one pixel is
about 0.32 mm at the image centre.

The gripper opens 40 mm, and the narrow objects are 20-25 mm wide, so it
has 7.5-10 mm of room on each side. A 0.5 mm position error is well inside
that.

## Limits

- **One height.** From a single distance, a slightly longer focal length
  with the camera slightly further away looks the same. Between the 26-view
  and 36-view rational fits, the focal length and the camera's z offset moved
  together: focal length +1.3%, z offset -4.9 mm (1.5% of the distance). Predictions at the calibrated height stay accurate,
  but at other heights the error can grow. 3-4 views about 10 cm lower and
  higher would fix this, and would also test it.
- **Left image edge.** No corners were seen in the left sixth of the image,
  so the lens model is extrapolated there.
- **Table height.** The board surface is at z = -0.7 mm; with the board
  and its plate 5 mm thick, the table is at z = -5.7 mm.
- **Object height.** Objects are not flat: the rim of a cup is far above the
  table. To place a pixel on the right height, the sorter must use each
  class's height. Otherwise a point seen off-centre is put too far out.

## Run

```bash
# on the board, camera free, arm reachable (read-only)
source /opt/tros/humble/setup.bash
FR5_IP=<controller ip> python3 scripts/capture_calib.py --out ~/calib --count 25
#   browser view: http://<board-ip>:8080/ ; a second run in the same folder adds views

# anywhere with OpenCV >= 4.7
python3 scripts/calibrate_camera.py ~/calib --out-dir config
```

## Using it

A pixel (u, v), seen with flange pose P, on a horizontal plane at height z:

1. `cv2.undistortPoints` with K and the distortion gives the ray
   (x, y, 1) in the camera frame.
2. T_base_camera = T(P) · T_flange_camera, with T(P) built from P as
   R = Rz(rz) · Ry(ry) · Rx(rx) and the translation in mm.
3. Intersect the ray, put into the base frame, with the plane at height z.

`scripts/camera_model.py` does this (`CameraModel.to_plane`, and
`footprint` for objects that are not flat). The sorter uses it (see
[sorter-node.md](sorter-node.md)).

To check the calibration later, leave the board where it lay and run
`scripts/check_calib_live.py` while the sorter pipeline runs. The first check
on 2026-12-11, from a pose not in the calibration set: 0.72 mm mean, 1.19 mm
max.
