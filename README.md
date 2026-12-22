# Robotics Visual Textbook (Android)

An interactive, ground-up Android visual textbook for robotics covering **IMUs, magnetometers, Lie theory ($SO(3), SE(3)$), state estimation on manifolds, Camera2, and projective geometry**.

## Architecture

- **`:core-math`** — 100% pure-Kotlin, platform-independent robotics math library (`Vec3`, `Mat3`, `SO3`, `Quat`) with JUnit unit tests.
- **`:app`** — Jetpack Compose UI + custom **OpenGL ES 3.0** 3D visualizer + Android `SensorManager` hub + built-in **Hardware & Crash Diagnostics** viewer (designed for smooth phone-only iteration without needing a desktop debugger).

## Curriculum Roadmap

### Track 1 — IMU, Lie Theory & 3D Visualization
1. **Chapter 1 — Sensor Physics & Coordinate Frames** *(Live in v0.1)*: Live 3D body/world frame viewport, specific force $\mathbf{f} = R^\top(\mathbf{a} - \mathbf{g})$, angular velocity $\boldsymbol{\omega}$, geomagnetic field $\mathbf{B}$, oscilloscope plots, and built-in theory notes.
2. **Chapter 2 — Rotations & the $SO(3)$ Manifold**: Euler gimbal lock vs. exponential map integration, $\mathfrak{so}(3)$ rotation-vector ball, and $\Delta t$ non-commutativity lab.
3. **Chapter 3 — Sensor Noise, Bias & Calibration**: 3D magnetometer ellipsoid fitting (hard/soft-iron correction), gyro bias estimation, and Allan deviation.
4. **Chapter 4 — Static Attitude Determination**: Wahba's problem / TRIAD from instantaneous gravity & magnetic vectors.
5. **Chapter 5 — Filtering on Manifolds**: Complementary filter & Error-State EKF (ES-EKF on $SO(3)$) with live $Q/R$ sliders, uncertainty cones, and yaw observability toggle.

### Track 2 — Camera2, Projective Geometry & Multi-View Vision *(Planned)*
- Pinhole intrinsics $K$, lens distortion, planar homographies, Zhang's camera calibration, epipolar geometry ($E, F$), and Visual-Inertial fusion.

## Installing on Your Android Phone (No PC Needed)

1. Open the **Releases** page of this repository and download `robotics-visual-textbook-debug.apk` from **Latest Debug APK** (or download the artifact from the latest **Actions** run).
2. Tap the downloaded `.apk` on your phone (enable *"Install unknown apps"* for your browser/Files app if prompted).
3. Open **Hardware & Diagnostics** (wrench icon on the home screen) to inspect your phone's IMU rates, OpenGL ES version, and Camera2 hardware levels.
