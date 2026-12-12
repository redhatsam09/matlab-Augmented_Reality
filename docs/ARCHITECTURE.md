# System Architecture

This document details the end-to-end software architecture, coordinate conventions, dual-path toolbox/fallback design, and module contracts for the **2D-to-3D Floor Plan Augmented Reality** system (MathWorks Excellence in Innovation Project #240).

---

## End-to-End Pipeline Diagram

```mermaid
flowchart TD
    A["Input Source (Demo Video / Image / User Video / Webcam)"] --> B["Camera Calibration (getCameraCalibration / calibrateFromCheckerboard)"]
    B --> C["Pose Estimation (estimateFloorPlanPose)"]

    C -->|"AprilTag Visible (readAprilTag / Pure Quad)"| D["3D Camera Extrinsics & Planar Homography"]
    C -->|"Tag Occluded or Markerless Mode (SIFT/ORB/KAZE + RANSAC)"| D

    D --> E["Bird's-Eye Rectification (rectifyFloorPlan)"]
    E --> F["Architectural Feature Detection (detectFloorPlanFeatures)"]
    F -->|"Walls (Hough), Doors (HSV), Windows (HSV), Furniture (PCA)"| G["3D Structural Model & Scale Mapping"]

    A --> H["Scene Lighting Estimation (estimateSceneLighting)"]
    D --> H

    G --> I["3D AR Overlay Renderer (renderAROverlay)"]
    H --> I
    D --> I

    I -->|"Depth-Sorted Painter's Algorithm + Occlusion Alpha + Labels + HUD"| J["Annotated AR Frame / Output Video / Showcase PNGs"]
```

---

## Unified Coordinate System Specification

Every module in the repository operates in a single right-handed world coordinate frame anchored to the printed A4 landscape floor-plan sheet (`0.297 m × 0.210 m`):

| Property | Specification |
| :--- | :--- |
| **World Origin** | `[0, 0, 0]` at the **bottom-left** corner of the paper sheet |
| **Paper Plane** | `Z = 0` |
| **+X Axis** | Along paper width, left to right (`0 .. 0.297 m`) |
| **+Y Axis** | Along paper height, bottom to top (`0 .. 0.210 m`) |
| **+Z Axis** | Normal to paper, pointing **out of the sheet toward the camera** |
| **Architectural Scale** | `spec.scaleFactor = 50` (`1 m` on paper = `50 m` real-world, e.g. `0.180 m × 0.150 m` footprint = `9.0 m × 7.5 m` apartment) |
| **Reference Image Mapping** | `paperToImagePx` / `imagePxToPaper` converts between paper meters `(x, y)` and `1754 × 1240` pixel coordinates (`150 DPI`, `+v` downward) |
| **Extrinsics Convention** | `camExtrinsics` (`rigidtform3d` or struct) transforms paper world points to camera coordinates: `p_cam = R * p_world + t'` |
| **Planar Homography** | `H_paperToFrame` (`3×3` column-vector matrix) maps `[x_paperM; y_paperM; 1]` directly to `[u; v; 1]` in the camera frame |

---

## Core Pipeline Stages

### 1. Floor Plan Specification & Printable Asset (`src/floorplan/`)
- **`createDefaultFloorPlanSpec.m`**: Defines the A4 sheet dimensions, color palette, `tag36h11` ID `0` AprilTag placement (`[0.045, 0.165]` m, `0.042 m` square), 7 walls, 4 doors, 5 windows, and 6 furniture items.
- **`generateFloorPlanSheet.m`**: Renders `assets/floorplan_printable.png` (`1754 × 1240` px at 150 DPI) with architectural grid, ruler ticks, corner fiducials, title block, north arrow, scale bar, and `tag36h11` fiducial, and saves `assets/floorplan_reference.mat`.
- **`prepareCustomFloorPlanSheet.m`**: Wraps any external 2D architectural image (`assets/samples/*`) onto a `1754 × 1240` A4 landscape sheet (`floorPlanBoundsM = [0.090, 0.025, 0.275, 0.185]`) with `tag36h11` ID `0` and corner fiducials, returning a compatible `customSpec`.
- **`paperToImagePx.m` / `imagePxToPaper.m`**: Exact bidirectional transforms between paper coordinates (meters) and reference image pixels.

### 2. Camera Calibration (`src/calibration/`)
- **`getCameraCalibration.m`**: Returns calibrated `cameraIntrinsics` (default `1280×720` with `FocalLength = [900, 900]`, `PrincipalPoint = [640, 360]`), loads `.mat` calibration files (`cameraIntrinsics`, `cameraParameters`, or struct), and rescales intrinsics cleanly for arbitrary target resolutions.
- **`calibrateFromCheckerboard.m`**: Programmatically calibrates from checkerboard image folders/stacks, mirroring the MATLAB Camera Calibrator App workflow.

### 3. Hybrid 6-DoF Pose Estimation (`src/pose/`)
- **`estimateFloorPlanPose.m`**: Supports `'auto'`, `'apriltag'`, `'markerless'`, and `'hybrid'` modes plus exponential temporal smoothing (`opts.prevPose`, `opts.smoothingAlpha`).
  - **AprilTag Path**: Detects the `tag36h11` ID `0` fiducial and computes 3D extrinsics + `H_paperToFrame`.
  - **Markerless Fallback Path**: Extracts multi-scale invariant features (`SIFT`/`ORB`/`KAZE`), performs ratio-test matching against the reference sheet, estimates a planar homography via RANSAC, decomposes `H` into `[R, t]`, and refines via Levenberg-Marquardt reprojection minimization.
  - In `'auto'` mode, if the AprilTag is occluded, the estimator transitions seamlessly to markerless tracking with temporal smoothing to suppress frame-to-frame jitter.

### 4. Perspective Rectification & CV Feature Extraction (`src/features/`)
- **`rectifyFloorPlan.m`**: Uses `H_paperToFrame` to warp the oblique camera frame into a normalized bird's-eye view matching `spec.imageSize`, validating corner visibility and homography conditioning (`rcond`).
- **`detectFloorPlanFeatures.m`**:
  - Applies local paper white-balance and shadow illumination normalization (`normalizePaperIllumination`) for invariance across Neutral, Warm, Cool, and Dim scenes.
  - Detects **doors** (green HSV mask) and **windows** (cyan HSV mask) first so wall merging can bridge door/window openings.
  - Detects **furniture** (orange/blue/purple HSV masks) with PCA-based orientation and semantic classification (`Sofa`, `CoffeeTable`, `DiningTable`, `KitchenCounter`, `Bed`, `Desk`).
  - Detects **walls** via low-chroma dark ink segmentation, morphological cleanup, centerline thinning, Hough line extraction, orthogonal snapping, and collinear gap merging, converting lengths to real-world meters via `spec.scaleFactor`.
  - Supports `'image'` (pure computer vision) and `'hybrid'` (spec-assisted recovery) detection modes.
- **`detectCustomFloorPlanWalls.m`**: Extracts structural walls from arbitrary external 2D drawings (solid CAD, textured/shadowed CAD, and double-stroke hand sketches) using local background normalization, adaptive Otsu dark-ink thresholding, morphological/connected-graph filtering to reject trees, furniture, and text labels, Hough line extraction, and double-stroke centerline merging.

### 5. Scene Lighting Adaptation & 3D AR Rendering (`src/rendering/`)
- **`estimateSceneLighting.m`**: Samples the visible paper sheet via `H_paperToFrame` (falling back to scene ROI if invalid) to estimate `ambientGain` (`[0.4, 1.4]`), normalized `rgbTint`, `meanLuminance`, and `colorTempLabel` (`'Warm'`, `'Neutral'`, `'Cool'`, or `'Dim'`).
- **`renderAROverlay.m`**:
  - Extrudes detected walls, doors (with angled door leaves & swing arcs), windows (with mullions & translucent glass panes), and specialized 3D furniture meshes.
  - Projects 3D vertices using `world2img` (when licensed) or vectorized `K * [R t]` with near-plane clipping.
  - Sorts faces back-to-front in camera space (painter's algorithm) and automatically applies alpha transparency (`alpha = 0.50`) to foreground walls that obscure interior walls or furniture.
  - Shades surfaces using `ambientGain * rgbTint * directionalShading`, draws real-world wall length annotations (`m`), furniture labels, and a live telemetry HUD.

### 6. Synthetic Validation Video & Pipeline Orchestration (`src/simulation/`, `src/pipeline/`)
- **`generateSyntheticARVideo.m`**: Produces `assets/demo_floorplan_video.avi` (`1280×720`, `24 fps`, `100` frames) and `assets/demo_video_metadata.mat` with exact ground-truth extrinsics, homographies, 4 lighting phases, and frames `62..74` AprilTag occlusion.
- **`runProject.m` & `src/pipeline/`**: Single entry point orchestrating `'demo'`, `'video'`, `'image'`, `'custom'`, `'webcam'`, `'calibrate'`, `'generate-assets'`, and `'test'` modes, caching detected architectural features periodically while updating 3D camera pose every frame. `runCustomFloorPlanAR.m` handles external floor plan sheet preparation, wall extraction, and synthetic oblique 3D AR rendering.

---

## Dual-Path Toolbox & Pure-MATLAB Design

Every core stage checks `license('test', 'Video_and_Image_Blockset')` (Computer Vision Toolbox) and `license('test', 'Image_Toolbox')` (Image Processing Toolbox) at runtime:

| Stage | Toolbox Path (CVT / IPT Licensed) | Pure-MATLAB Fallback Path |
| :--- | :--- | :--- |
| **Calibration** | `detectCheckerboardPoints`, `generateCheckerboardPoints`, `estimateCameraParameters`, `cameraIntrinsics` | Hessian saddle + ChESS X-corner lattice detector + Zhang planar calibration + LM refinement (`private/`) |
| **AprilTag Pose** | `readAprilTag` | Adaptive-threshold quad detector + parabolic subpixel edge refinement + `tag36h11` decoder (`private/detectAprilTagPure.m`) |
| **Markerless Pose** | `detectSIFTFeatures` / `detectORBFeatures` / `detectKAZEFeatures`, `extractFeatures`, `matchFeatures`, `estgeotform2d` | Multi-scale Harris + 128-D gradient descriptor + Lowe ratio test + RANSAC DLT + LM pose refinement (`private/detectAndMatchFeaturesPure.m`) |
| **Rectification** | `projtform2d` + `imwarp` | Vectorized bilinear projective warp (`rectifyFloorPlan.m`) |
| **Wall & Region CV** | `hough`, `houghpeaks`, `houghlines`, `imopen`/`imclose`, `bwmorph`, `regionprops` | Standard Hough transform, separable morph filters, Zhang-Suen thinning, flood-fill components (`src/features/private/`) |
| **3D Projection** | `rigidtform3d`, `world2img` | Vectorized `K * [R t]` projection with near-plane clipping + compatible struct (`renderAROverlay.m`) |

This ensures full functionality in interactive desktop MATLAB sessions with toolboxes **and** in headless CI or base-MATLAB containers.
