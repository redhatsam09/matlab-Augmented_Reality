# Camera Calibration Guide

Accurate camera intrinsics (`FocalLength`, `PrincipalPoint`, `RadialDistortion`, `TangentialDistortion`) ensure that 3D walls, doors, windows, and furniture align tightly with the printed floor-plan sheet across steep viewing angles.

This project supports **two calibration workflows**:
1. **Interactive:** MATLAB **Camera Calibrator App** (recommended when Computer Vision Toolbox is installed).
2. **Programmatic / Automated:** `calibrateFromCheckerboard` or `runProject('calibrate', ...)` (works with Computer Vision Toolbox **and** in pure base MATLAB).

If you only want to try the demo or use approximate `1280×720` webcam intrinsics, `getCameraCalibration()` supplies calibrated defaults automatically (`FocalLength = [900, 900]`, `PrincipalPoint = [640, 360]`, `ImageSize = [720, 1280]`).

---

## 1. Preparing & Capturing Checkerboard Images

1. **Print a flat checkerboard pattern:**
   - Standard patterns (e.g., `7×10` or `8×11` squares, `20–30 mm` square size) work best.
   - In MATLAB with Computer Vision Toolbox, you can generate a printable pattern directly:
     ```matlab
     % Print or open MATLAB's built-in checkerboard pattern PDF if available,
     % or generate a high-DPI PNG programmatically:
     I = checkerboard(150, 4, 5) > 0.5; % 8x10 squares (150 px per square)
     imwrite(I, 'checkerboard_8x10.png');
     ```
   - Mount the printed checkerboard on a **rigid, flat surface** (clipboard, foam board, or tabletop). Never hold a floppy sheet by hand.
2. **Measure the printed square size** in millimeters with a ruler (e.g., `25` mm). Do not assume print scaling was 100% without measuring.
3. **Capture 10–20 calibration photos** using the exact camera and resolution you plan to use for AR:
   - Keep zoom/autofocus locked if possible.
   - Vary camera tilt (`15°–45°`), rotation, and distance so the checkerboard covers the center, corners, and edges of the image frame.
   - Avoid motion blur and harsh specular glare.
   - Save images in a folder such as `calibration_images/` (`.png`, `.jpg`, `.jpeg`, `.bmp`, or `.tif`).

---

## 2. Option A: MATLAB Camera Calibrator App (Interactive)

1. Open the app from the MATLAB **Apps** tab (**Image Processing and Computer Vision → Camera Calibrator**) or run:
   ```matlab
   cameraCalibrator
   ```
2. Click **Add Images → From folder** and select your `calibration_images/` directory.
3. Enter the measured **Square Size** in **millimeters** (e.g., `25`).
4. Click **Calibrate** (leave Radial Distortion at **2 Coefficients** initially; enable **Skew** or **Tangential Distortion** only if lenses show strong decentering).
5. Inspect the **Reprojection Errors** bar chart:
   - Remove outlier images with unusually high mean reprojection error (`> 0.5–1.0 px`) and click **Calibrate** again.
6. Click **Export Camera Parameters → Export Camera Parameters to Workspace** as `cameraParams`, then save it to disk:
   ```matlab
   intrinsics = cameraParams.Intrinsics;
   save('my_camera_calibration.mat', 'intrinsics', 'cameraParams');
   ```
7. Use the saved file in the AR pipeline:
   ```matlab
   intrinsics = getCameraCalibration('my_camera_calibration.mat');
   ```

---

## 3. Option B: Programmatic Calibration (`calibrateFromCheckerboard` / `runProject`)

You can run calibration from the MATLAB Command Window or headless batch scripts using `calibrateFromCheckerboard` (`src/calibration/calibrateFromCheckerboard.m`):

```matlab
% Calibrate from a folder of checkerboard images (square size = 25 mm)
[intrinsics, camParams, reprojectionErrors] = calibrateFromCheckerboard('calibration_images', 25);

% Save for reuse in AR sessions
save('my_camera_calibration.mat', 'intrinsics', 'camParams');
```

Or invoke via the main entry point:

```matlab
runProject('calibrate', 'InputPath', 'calibration_images', 'SquareSizeMm', 25, ...
    'OutputMat', 'my_camera_calibration.mat');
```

### Supported Options (`opts` struct for `calibrateFromCheckerboard`)

| Field | Default | Description |
| :--- | :--- | :--- |
| `boardSize` | `[]` (auto) | Optional `[squareRows, squareCols]` if automatic detection needs disambiguation |
| `numRadialDistortionCoefficients` | `2` | Number of radial distortion coefficients (`2` or `3`) |
| `estimateSkew` | `false` | Estimate pixel skew |
| `estimateTangentialDistortion` | `false` | Estimate tangential lens distortion (`p1, p2`) |
| `worldUnits` | `'millimeters'` | World coordinate units |

---

## 4. Loading & Rescaling Intrinsics (`getCameraCalibration`)

`getCameraCalibration` (`src/calibration/getCameraCalibration.m`) normalizes any `cameraIntrinsics`, `cameraParameters`, or calibration `.mat` file and automatically rescales `FocalLength` and `PrincipalPoint` if your runtime video resolution differs from the calibration resolution:

```matlab
% 1. Default 1280x720 intrinsics
K_default = getCameraCalibration();

% 2. Default intrinsics scaled to 1920x1080 ([height, width])
K_1080p = getCameraCalibration([1080, 1920]);

% 3. Load saved .mat calibration
K_cam = getCameraCalibration('my_camera_calibration.mat');

% 4. Load saved .mat calibration and rescale for 720p streaming
K_cam_720p = getCameraCalibration('my_camera_calibration.mat', [720, 1280]);
```

---

## 5. Troubleshooting

| Symptom | Likely Cause | Fix |
| :--- | :--- | :--- |
| `Failed to detect at least 2 valid checkerboard patterns` | Blur, glare, cropped board corners, or tiny board in frame | Re-capture sharper photos with full checkerboard border visible and even lighting |
| High reprojection error (`> 1.0 px`) | Paper was curved/bent during capture, or wrong `squareSizeMm` | Mount checkerboard on a flat rigid board and verify square size with a ruler |
| 3D walls drift or scale incorrectly at oblique angles | Uncalibrated focal length mismatch (using default on wide-angle phone lens) | Calibrate the exact camera/resolution and pass the `.mat` file via `'CalibrationPath'` / `getCameraCalibration` |
