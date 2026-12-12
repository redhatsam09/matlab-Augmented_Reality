# Real-Time Webcam & Mobile Deployment Guide

This guide covers **Project #240 Advanced Work** deployment paths for running the 2D-to-3D Floor Plan AR pipeline in real time using:
1. **Desktop USB Webcam** (`webcam` via MATLAB Support Package for USB Webcams)
2. **Smartphone / Tablet Camera Streaming** via **MATLAB Mobile** or **IP Camera Streaming** (`ipcam`)
3. **Standalone C/C++ & Mobile App Generation** via **MATLAB Coder** (Android / iOS)

---

## 1. Live Desktop USB Webcam Mode

### Prerequisites
- **MATLAB Support Package for USB Webcams** (installed and verified in R2026b via `webcamlist`).
- Printed floor-plan sheet (`assets/floorplan_printable.png`) on a flat desk with good, even lighting.

### Running Live AR
```matlab
% List available cameras
webcamlist

% Launch live AR overlay on the default webcam
runProject('webcam')

% Or specify camera index/name, pose mode, and custom calibration
runProject('webcam', 'PoseMode', 'auto', 'DetectionMode', 'image', ...
    'CalibrationPath', 'my_camera_calibration.mat')
```

If no physical webcam is attached (e.g., headless server or CI), `runProject('webcam')` checks `webcamlist` gracefully, reports a clear message with alternative modes (`'demo'`, `'video'`, `'image'`), and exits cleanly without throwing an unhandled error.

---

## 2. Streaming from a Phone / Tablet to MATLAB

You can stream live camera frames from an Android or iOS device directly into MATLAB on your workstation, giving you handheld AR motion over the printed floor plan.

### Option A: IP Camera Stream (`ipcam`) — Lowest Latency Live Video
1. Install an MJPEG/RTSP IP webcam app on your phone (e.g., *IP Webcam* on Android or *EpocCam* / *iVCam* / *RTSP Camera* on iOS) connected to the **same Wi-Fi network** as your PC.
2. For *EpocCam* / *iVCam* / *Camo* (virtual USB webcam drivers), your phone appears directly in `webcamlist` and works out of the box with `runProject('webcam')`.
3. For an HTTP MJPEG stream (via *MATLAB Support Package for IP Cameras*):
   ```matlab
   cam = ipcam('http://<PHONE_IP>:8080/video');
   state = struct( ...
       'spec', createDefaultFloorPlanSpec(), ...
       'refImageGray', rgb2gray(imread('assets/floorplan_printable.png')), ...
       'intrinsics', getCameraCalibration([720, 1280])); % or your calibrated phone .mat
   opts = struct('poseMode', 'auto', 'detectionMode', 'image', 'redetectInterval', 15);

   fig = figure('Name', 'Mobile IP-Cam Floor Plan AR');
   while ishandle(fig)
       frame = snapshot(cam);
       [annotated, ~, state] = processARFrame(frame, state, opts);
       imshow(annotated);
       drawnow limitrate;
   end
   ```

### Option B: MATLAB Mobile (`mobiledev`) — Camera + IMU Sensor Fusion
With **MATLAB Mobile** installed on iOS or Android and **MATLAB Support Package for Android/Apple iOS Sensors** on desktop:
1. Enable **Connect to MATLAB** in MATLAB Mobile (over MathWorks Cloud or local network).
2. On desktop MATLAB:
   ```matlab
   m = mobiledev;
   cam = camera(m, 'back');
   cam.Resolution = '1280x720';
   ```
3. Capture frames in a loop (`img = snapshot(cam, 'manual')`) and pass each frame to `processARFrame(...)`.
4. **Advanced Sensor Fusion Tip:** `mobiledev` also streams phone **Orientation** (`m.Orientation`), **AngularVelocity**, and **Acceleration**, which can be used as a fallback prior during fast camera pans or full-sheet occlusion.

---

## 3. Standalone Mobile Deployment with MATLAB Coder (C/C++ → Android / iOS)

To run the AR pipeline **on-device** at native speed without a desktop MATLAB connection, compile the core per-frame pipeline to portable C/C++ using **MATLAB Coder**.

### Recommended Codegen Architecture
Keep file I/O (`imread`, `VideoReader`, `load`) on the native Swift/Kotlin app side, and generate C/C++ for the pure numerical frame-processing kernel:

1. **Entry-point function for codegen** (`processARFrame_codegen.m`):
   - Inputs: `frameRGB` (`uint8`, fixed or bounded `[720, 1280, 3]`), `refGray` (`uint8`), `K` (`3×3 double`), `cachedFeatures` struct, `prevPose` struct.
   - Outputs: `annotatedFrame` (`uint8`), updated `poseResult`, updated `cachedFeatures`.
2. **Codegen Readiness Notes for Existing `src/` Modules:**
   - `renderAROverlay.m` and `estimateSceneLighting.m` are written in **pure vectorized MATLAB** without `figure`/`patch` graphics calls, making them well-suited for C/C++ translation once dynamic cell arrays/structs are bounded.
   - Replace `license('test', ...)` runtime checks with compile-time constants (`coder.target('MATLAB')`) in a codegen wrapper so MATLAB Coder emits only the C-compatible pure-MATLAB or OpenCV-backed code path.
   - Pre-allocate `features.walls`, `doors`, `windows`, and `furniture` with `coder.varsize` upper bounds (e.g., max 64 walls, 32 doors, 32 windows, 64 furniture blocks).
3. **Generate C++ Static Library / Android / iOS Package:**
   ```matlab
   cfg = coder.config('lib');
   cfg.TargetLang = 'C++';
   cfg.GenerateReport = true;
   % For Android/iOS, configure hardware/toolchain or export C++ sources into
   % Android Studio (JNI + NDK) or Xcode (Objective-C++ / Swift bridging header).
   codegen -config cfg processARFrame_codegen -args { ...
       coder.typeof(uint8(0), [720 1280 3]), ...
       coder.typeof(uint8(0), [1240 1754]), ...
       coder.typeof(0, [3 3]) }
   ```
4. **Integrate on Mobile:**
   - **Android (Kotlin + JNI + CameraX):** Pass `ImageProxy` RGB/YUV frames via JNI `jbyteArray` / `AHardwareBuffer` to the generated `processARFrame_codegen` C++ entrypoint and draw the returned `uint8` RGB buffer onto a `SurfaceView` / `TextureView`.
   - **iOS (Swift + AVFoundation + Metal/UIImage):** Pass `CVPixelBuffer` RGB bytes via an Objective-C++ `.mm` bridge to the generated C++ library and display the output frame in an `MTKView` or `UIImageView`.

---

## 4. Real-Time Performance Tips

- **Cache Feature Detection Across Frames:** Architectural elements (walls, doors, windows, furniture) on a printed floor plan are static. Detect features (`detectFloorPlanFeatures`) on the first valid rectified frame and re-detect every `15–30` frames (or on user trigger), while running lightweight pose tracking (`estimateFloorPlanPose`) and 3D AR rendering (`renderAROverlay`) on **every** frame.
- **Keep `720p` (`1280×720`) Capture Resolution:** Higher resolutions (`4K`) slow down homography warping and pixel rasterization with negligible pose accuracy gain.
- **Calibrate Your Device Lens:** Smartphone cameras often have wider fields of view (`~65°–78°`) than the default `[900, 900]` px focal length; calibrate once using `docs/CAMERA_CALIBRATION_GUIDE.md` for rock-solid 3D registration.
