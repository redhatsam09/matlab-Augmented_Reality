# Contributing to 2D-to-3D Floor Plan AR

Thank you for contributing to the **2D-to-3D Floor Plan Augmented Reality** project (MathWorks Excellence in Innovation Project #240).

---

## Development Setup

1. **MATLAB Version:** MATLAB **R2026b** (or newer) recommended.
2. **Recommended Toolboxes:**
   - Computer Vision Toolbox
   - Image Processing Toolbox
   - Image Acquisition Toolbox & MATLAB Support Package for USB Webcams (for live webcam/mobile streaming)
3. **Headless / Base-MATLAB Compatibility:**
   Every module in `src/` is designed with a **dual-path architecture** that uses Computer Vision Toolbox / Image Processing Toolbox functions when licensed and falls back to pure-MATLAB implementations when running in base MATLAB or headless batch environments.

---

## Repository Conventions

### 1. Coordinate System Standard
All modules strictly adhere to the unified paper-plane coordinate frame defined in `src/floorplan/createDefaultFloorPlanSpec.m`:
- **Paper Plane:** `Z = 0`
- **Origin:** `[0, 0, 0]` at the **bottom-left** corner of the A4 landscape sheet (`0.297 m × 0.210 m`)
- **Axes:** `+X` right (`0 .. 0.297 m`), `+Y` up (`0 .. 0.210 m`), `+Z` out of the paper toward the camera
- **Scale:** `spec.scaleFactor = 50` (1 meter on paper = 50 meters in architectural space)
- **Camera Extrinsics:** `poseResult.camExtrinsics` (`rigidtform3d` or compatible struct) maps paper world coordinates to camera coordinates (`p_cam = R * p_world + t'`).

### 2. Dual-Path Toolbox Guards
When adding or editing computer vision / image processing code:
- Gate toolbox calls using `license('test', 'Video_and_Image_Blockset')` (Computer Vision Toolbox) and `license('test', 'Image_Toolbox')` (Image Processing Toolbox).
- Provide a deterministic pure-MATLAB fallback in `private/` or the same file so `runProject('test')` passes even without toolbox licenses.
- Keep all rendering and feature extraction headless-safe (`matlab -batch`), without requiring interactive figures unless `ShowUI` is explicitly `true`.

### 3. Code Style
- Clear MATLAB function docstrings (`%FUNCTIONNAME ...`) documenting inputs, outputs, and coordinate conventions.
- Descriptive variable names and small, modular helpers (place internal helpers in module `private/` folders).
- Vectorize inner rendering and image-warping loops where possible to maintain real-time throughput.

---

## Testing & Verification

Before opening a pull request, run the full automated test suite and end-to-end demo from the repository root:

```matlab
% Run all unit and integration tests
runProject('test')

% Run the zero-config end-to-end demo and inspect results/
runProject('demo')
```

From the command line (headless):

```bash
matlab -batch "runProject('test')"
matlab -batch "runProject('demo')"
```

If you modify rendering, feature detection, or pose estimation:
1. Verify all tests in `tests/runAllTests.m` pass with 0 failures.
2. Visually inspect the showcase images generated in `results/` to confirm 3D wall alignment, occlusion transparency, lighting adaptation, and dimension labels.
3. Update relevant documentation in `docs/` if any function signatures or options change.

---

## Pull Request Process

1. Fork or branch from `main`.
2. Keep changes focused and well-documented.
3. Fill out `.github/PULL_REQUEST_TEMPLATE.md` with your `runProject('test')` results.
4. Ensure GitHub Actions CI (`.github/workflows/matlab_ci.yml`) passes cleanly.
