# 2D-to-3D Floor Plan Augmented Reality Visualizer

[![MATLAB](https://img.shields.io/badge/MATLAB-R2026b%2B-0076A8?logo=mathworks&logoColor=white)](https://www.mathworks.com/products/matlab.html)
[![Computer Vision Toolbox](https://img.shields.io/badge/Computer%20Vision%20Toolbox-Supported-orange)](https://www.mathworks.com/products/computer-vision.html)
[![MathWorks Excellence in Innovation](https://img.shields.io/badge/MathWorks%20Project-%23240-blue)](https://github.com/mathworks/MATLAB-Simulink-Challenge-Project-Hub)
[![License: MIT](https://img.shields.io/badge/License-MIT-green.svg)](LICENSE)

> **Visualize printed 2D architectural floor plans as interactive, lighting-adapted 3D augmented reality models in MATLAB.**  
> Built for **MathWorks Excellence in Innovation Project #240** (*Augmented Reality Visualization of 2D Architectural Floor Plans*).

---

## Overview & Motivation

Reading 2D architectural blueprints makes spatial proportions, room flow, wall heights, and furniture clearances difficult to judge before construction. This project bridges 2D paper drawings and 3D spatial visualization by tracking a printed A4 floor-plan sheet in real time, extracting walls, doors, windows, and furniture via computer vision, and projecting a **lighting-adapted, occlusion-aware 3D architectural model** directly onto the camera feed.

Every stage uses a **dual-path architecture**: leveraging **Computer Vision Toolbox** and **Image Processing Toolbox** (`readAprilTag`, `detectSIFTFeatures`, `estgeotform2d`, `houghlines`, `world2img`, `rigidtform3d`, `cameraIntrinsics`) when licensed, while providing full **pure-MATLAB fallbacks** so the entire pipeline and test suite run cleanly even in base-MATLAB or headless CI environments.

---

## Feature Matrix (Core + All 5 Advanced Work Extensions)

| Category | Capability | Implementation |
| :--- | :--- | :--- |
| **Core** | Printable 2D Floor Plan + AprilTag Fiducial | `createDefaultFloorPlanSpec`, `generateFloorPlanSheet` (`tag36h11` ID `0`, A4 landscape `1:50`) |
| **Core** | 6-DoF Camera Pose & Planar Homography | `estimateFloorPlanPose` (`apriltag`, `markerless`, `hybrid`, `auto` with temporal smoothing) |
| **Core** | Perspective Rectification & CV Feature Extraction | `rectifyFloorPlan`, `detectFloorPlanFeatures` (Hough walls, HSV doors/windows, PCA furniture) |
| **Core** | Extruded 3D AR Overlay & Metric Labels | `renderAROverlay` (3D walls, door panels + swing arcs, window mullions + glass, furniture, wall lengths) |
| **Advanced #1** | **Markerless Feature Tracking & Occlusion Fallback** | Seamless `auto` transition from AprilTag to `SIFT`/`ORB`/`KAZE` + RANSAC when the tag is occluded |
| **Advanced #2** | **Dynamic Scene Lighting & Color Adaptation** | `estimateSceneLighting` adapts AR brightness & tint across `Neutral`, `Warm`, `Cool`, and `Dim` scenes |
| **Advanced #3** | **Depth-Sorted Occlusion Transparency** | Camera-space painter's algorithm renders foreground walls translucent (`alpha = 0.50`) over interior rooms |
| **Advanced #4** | **Programmatic Checkerboard Calibration** | `calibrateFromCheckerboard` & `getCameraCalibration` (mirrors Camera Calibrator App + auto-rescaling) |
| **Advanced #5** | **Real-Time Webcam & Mobile Deployment Path** | `runProject('webcam')` live feed + `docs/MOBILE_DEPLOYMENT_GUIDE.md` (`ipcam`, `mobiledev`, MATLAB Coder) |

---

## Visual Showcase

### End-to-End Pipeline Overview (`AprilTag` Tracking & Occluded `Markerless` Fallback)
![End-to-End AR Overview](results/showcase_overview.png)

### Dynamic Scene Lighting Adaptation (`Neutral` → `Warm` → `Cool` → `Dim`)
![Scene Lighting Comparison](results/showcase_lighting_comparison.png)

### Occlusion-Aware Transparency, Feature Detection & Pose Accuracy
| Occlusion Transparency | CV Feature Detection | Hybrid Pose Modes & Error |
| :---: | :---: | :---: |
| ![Occlusion Transparency](results/showcase_occlusion_transparency.png) | ![Feature Detection](results/showcase_feature_detection.png) | ![Pose Modes](results/showcase_pose_modes.png) |

### Custom External 2D Floor Plans (`runProject('custom', ...)`)
Arbitrary external CAD drawings, textured/shadowed blueprints, and hand-sketched floor plans are automatically wrapped onto an A4 `tag36h11` printable sheet (`prepareCustomFloorPlanSheet`), filtered for structural walls (`detectCustomFloorPlanWalls`), and rendered into 3D perspective AR (`runCustomFloorPlanAR`):

| Clean CAD Walls (`15` walls, `30.55 m`) | Detailed Textured CAD (`36` walls, `33.71 m`) | Hand-Sketched 2BD/2BA (`20` walls, `30.73 m`) |
| :---: | :---: | :---: |
| ![Clean CAD Showcase](results/samples/floorplan_clean_walls_custom_ar_showcase.png) | ![Detailed CAD Showcase](results/samples/floorplan_detailed_cad_custom_ar_showcase.png) | ![Hand Sketch Showcase](results/samples/floorplan_hand_sketch_2bd2ba_custom_ar_showcase.png) |

---

## Quickstart

Clone or open `/MATLAB Drive` in MATLAB **R2026b+** and run the zero-config entry point:

```matlab
% Zero-config end-to-end demo:
% Generates missing assets, runs the 100-frame synthetic AR video,
% writes results/ar_demo_output.avi and results/showcase_*.png, and prints metrics.
results = runProject();
```

Or run headless from your terminal:

```bash
matlab -batch "runProject()"
```

### Supported `runProject` Modes

| Mode | Command Example | Description |
| :--- | :--- | :--- |
| **`'demo'`** *(default)* | `runProject()` or `runProject('demo')` | Generates missing assets, runs the full AR pipeline on `assets/demo_floorplan_video.avi`, exports `results/ar_demo_output.avi` + 5 `results/showcase_*.png` images |
| **`'video'`** | `runProject('video', 'InputPath', 'my_video.mp4')` | Runs the AR pipeline on any user-recorded video of a printed floor plan |
| **`'image'`** | `runProject('image', 'InputPath', 'assets/floorplan_printable.png')` | Runs pose, CV extraction, lighting, and 3D rendering on a single image (auto-falls back to `'custom'` if lacking the default AprilTag layout) |
| **`'custom'`** | `runProject('custom', 'InputPath', 'assets/samples/floorplan_hand_sketch_2bd2ba.png')` | Places any external 2D plan onto an A4 AprilTag sheet, extracts structural walls, and exports printable sheet + 3D AR showcase to `results/samples/` |
| **`'webcam'`** | `runProject('webcam', 'CameraIndex', 1)` | Launches the real-time USB webcam AR loop (exits cleanly with setup instructions if no webcam is attached) |
| **`'calibrate'`** | `runProject('calibrate', 'InputPath', 'calib_imgs', 'SquareSizeMm', 25)` | Runs checkerboard calibration and saves `camera_calibration.mat` |
| **`'generate-assets'`** | `runProject('generate-assets')` | Regenerates `assets/floorplan_printable.png`, `assets/floorplan_reference.mat`, and `assets/demo_floorplan_video.avi` |
| **`'test'`** | `runProject('test')` | Runs the full automated test suite (`tests/runAllTests.m`) |

### `runProject` Name-Value Parameters

```matlab
results = runProject(mode, Name, Value, ...)
```

- `'PoseMode'`: `'auto'` *(default)* \| `'apriltag'` \| `'markerless'` \| `'hybrid'`
- `'DetectionMode'`: `'image'` *(default)* \| `'hybrid'`
- `'FeatureType'`: `'SIFT'` *(default)* \| `'ORB'` \| `'KAZE'`
- `'ShowUI'`: `false` *(default, headless-safe)* \| `true`
- `'OutputDir'`: `'results'` *(default; `'results/samples'` for `'custom'` mode)*
- `'MaxFrames'`: `inf` *(default)*
- `'InputPath'`, `'OutputVideo'`, `'OutputImage'`, `'OutputMat'`, `'CalibrationPath'`
- `'SquareSizeMm'`: `25` *(default)*, `'ScaleFactor'`: `50` *(default — paper-to-world architectural scale for `'custom'` mode)*
- `'RedetectInterval'`: `25` *(default — re-runs 2D CV feature extraction every N frames while tracking pose every frame)*
- `'SmoothingAlpha'`: `0.65` *(default — temporal pose smoothing factor in `(0, 1]`)*
- `'EnableTransparency'`: `true` *(default)*, `'ShowLabels'`: `true`, `'ShowFurnitureLabels'`: `true`, `'ShowHUD'`: `true`
- `'CameraIndex'`: `1` *(default)*, `'Verbose'`: `true`

---

## Printable Floor Plan Sheet

To test with a real camera or smartphone:
1. Open and print **[`assets/floorplan_printable.png`](assets/floorplan_printable.png)** at **100% scale** (*Actual Size* / *No Scaling*) on **A4 landscape** paper (`297 mm × 210 mm`).
2. Place the sheet flat on a well-lit desk or table.
3. The sheet includes:
   - `tag36h11` ID `0` AprilTag fiducial (`42 mm × 42 mm`) for metric 6-DoF initialization
   - 4-room `1:50` architectural blueprint (`9.0 m × 7.5 m` apartment: Living, Kitchen, Study, Bedroom)
   - High-contrast corner fiducials, metric scale bar, and ruler ticks for robust markerless SIFT/ORB/KAZE tracking

---

## Camera Calibration & Mobile Deployment

- **Camera Calibration:** Follow [`docs/CAMERA_CALIBRATION_GUIDE.md`](docs/CAMERA_CALIBRATION_GUIDE.md) to calibrate your webcam or smartphone camera using either the interactive **MATLAB Camera Calibrator App** or programmatic `runProject('calibrate', ...)`. Pass the resulting `.mat` file via `'CalibrationPath'`.
- **Real-Time Webcam & Mobile Deployment:** Follow [`docs/MOBILE_DEPLOYMENT_GUIDE.md`](docs/MOBILE_DEPLOYMENT_GUIDE.md) for live USB `webcam` capture, smartphone streaming via **MATLAB Mobile** (`mobiledev`) or **IP Camera** (`ipcam`), and **MATLAB Coder** C/C++ generation for Android / iOS.
- **System Architecture & Coordinate Spec:** See [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md) for the Mermaid pipeline diagram, `Z = 0` paper-plane coordinate convention, and dual-path toolbox/fallback design.

---

## Repository Structure

```text
.
├── runProject.m                          # Single main entry point for all modes
├── LICENSE                               # MIT License
├── CONTRIBUTING.md                       # Contribution & dual-path guidelines
├── README.md                             # Project documentation
├── .github/
│   ├── ISSUE_TEMPLATE/                   # Bug report & feature request templates
│   ├── PULL_REQUEST_TEMPLATE.md          # PR checklist
│   └── workflows/matlab_ci.yml           # GitHub Actions CI (test + demo)
├── assets/
│   ├── floorplan_printable.png           # Printable A4 1:50 sheet + tag36h11 ID 0
│   ├── floorplan_reference.mat           # Reference spec, RGB/gray sheet, tag grid
│   ├── demo_floorplan_video.avi          # 100-frame synthetic validation video (1280x720)
│   ├── demo_video_metadata.mat           # Exact per-frame ground-truth poses & lighting
│   └── samples/                          # External CAD & hand-sketch sample floor plans
├── docs/
│   ├── ARCHITECTURE.md                   # System diagram, coordinates, dual-path design
│   ├── CAMERA_CALIBRATION_GUIDE.md       # Camera Calibrator App + programmatic guide
│   └── MOBILE_DEPLOYMENT_GUIDE.md        # Webcam, MATLAB Mobile/ipcam, MATLAB Coder guide
├── results/
│   ├── ar_demo_output.avi                # Annotated AR demo video output
│   ├── showcase_*.png                    # Generated visual showcase figures
│   └── samples/                          # Custom floor plan printable sheets & 3D showcases
├── src/
│   ├── floorplan/                        # Spec, coordinate transforms, custom sheet prep
│   ├── calibration/                      # Intrinsics loader & checkerboard calibrator
│   ├── pose/                             # Hybrid AprilTag + markerless 6-DoF pose
│   ├── features/                         # Rectification, Hough/HSV/PCA & custom wall CV
│   ├── rendering/                        # Scene lighting & occlusion-aware 3D renderer
│   ├── simulation/                       # Synthetic multi-angle AR video generator
│   └── pipeline/                         # Frame processing, custom/video/webcam loops
└── tests/
    ├── runAllTests.m                     # Automated test runner
    ├── testFloorPlanAndSim.m             # Spec, coordinate round-trip, AprilTag, AVI tests
    ├── testCalibrationAndPose.m          # Calibration, AprilTag, markerless, smoothing tests
    ├── testFeatureDetection.m            # Rectification, wall scaling, lighting invariance
    ├── testARRendering.m                 # Lighting, 3D projection, alpha blending, HUD tests
    ├── testCustomFloorPlans.m            # Custom CAD/sketch pipeline & image fallback tests
    └── testEndToEndPipeline.m            # End-to-end runProject mode verification
```

---

## Verified Test & Benchmark Summary

All checks below were executed on **MATLAB R2026b Update 2** (`matlab -batch`):

### Automated Test Suite (`runProject('test')`)
- **Result:** **23 / 23 PASSED** (`0 FAILED`, `137.46 s` total runtime across all 6 test suites in `tests/`).

### End-to-End Demo Benchmark (`runProject('demo')`, 100 frames at `1280×720`)
| Metric | Observed Result |
| :--- | :--- |
| **Pose Tracking Success** | **100 / 100 (100.0%)** valid poses (`AprilTag = 87`, `Markerless = 13`) |
| **AprilTag Occlusion Fallback (Frames 62–74)** | **13 / 13 (100.0%)** seamless markerless recovery |
| **Mean Reprojection Error** | **0.137 px** (mean confidence `0.97`) |
| **Ground-Truth Pose Accuracy** | **4.65 mm** mean translation error (`4.78 mm` median), **0.818°** mean rotation error (`0.734°` median) |
| **Detected Architectural Elements** | **7 / 7** walls, **4 / 4** doors, **5 / 5** windows, **6 / 6** furniture items |
| **Scaled Wall Length Accuracy** | **48.59 m** detected vs. **49.50 m** reference (**1.841%** error) |
| **Rendering & Pipeline Throughput** | **25.8 FPS** 3D AR renderer (`renderAROverlay`), **1.9 FPS** steady-state / **1.8 FPS** overall end-to-end |

---

## References & Attribution

This repository implements **MathWorks Excellence in Innovation Project #240**: *Augmented Reality Visualization of 2D Architectural Floor Plans*.

1. **MathWorks Excellence in Innovation — Project #240:** *Augmented Reality Visualization of 2D Architectural Floor Plans*, [MATLAB & Simulink Challenge Project Hub](https://github.com/mathworks/MATLAB-Simulink-Challenge-Project-Hub).
2. **MathWorks Computer Vision Toolbox Documentation:** *Estimate Camera Pose from AprilTags, Camera Calibration, Planar Homography (`estgeotform2d`), and 3D-to-2D Projection (`world2img`)*, [MathWorks Documentation](https://www.mathworks.com/help/vision/).

## License

Released under the **MIT License** — see [`LICENSE`](LICENSE) for details.
