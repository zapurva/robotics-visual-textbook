# Robotics Visual Textbook (Android)

An interactive, ground-up Android visual textbook for robotics covering **IMUs, magnetometers, Lie theory ($SO(3), SE(3)$), state estimation on manifolds, Camera2, and projective geometry**.

## Architecture

- **`:core-math`** — 100% pure-Kotlin, platform-independent robotics math library covering Track 1 (`Vec3`, `Mat3`, `SO3`, `Quat`, `CalibrationAndNoise`, `StaticAttitude`, `ManifoldFilters`, `LinearAlgebra` direct thin SVD/QR & eigensolvers) and Track 2 (`SE3`, `CameraModel`, `Homography`, `CameraCalibration`, `EpipolarGeometry`, `ImageFeatures`, `VisualInertial`) with comprehensive JUnit unit tests.
- **`:app`** — Jetpack Compose UI + offline KaTeX textbook reader + custom **OpenGL ES 3.0** 3D visualizer + Android `SensorManager` hub + **`Camera2Controller`** (manual focus lock, OIS control, 4-orientation intrinsics/preview crop, and hardware-timestamped `YUV_420_888` frame capture) + built-in **Hardware & Crash Diagnostics** viewer (designed for smooth phone-only iteration without needing a desktop debugger).

## Curriculum Roadmap

### Track 1 — IMU, Lie Theory & 3D Visualization *(Complete in v0.5.0 — Offline LaTeX + Interactive 3D Labs)*
1. **Chapter 1 — Sensor Physics & Coordinate Frames:** Live 3D body/world frame viewport, specific force $\mathbf{f} = R^\top(\mathbf{a} - \mathbf{g})$, angular velocity $\boldsymbol{\omega}$, geomagnetic field $\mathbf{B}$, oscilloscope plots, and standalone textbook derivations.
2. **Chapter 2 — Rotations & the $SO(3)$ Manifold:** Euler gimbal lock vs. exponential map integration, $\mathfrak{so}(3)$ $\pi$-ball trajectory & right Jacobian $J_r^{-1}$, and $\Delta t$ BCH coning lab.
3. **Chapter 3 — Sensor Noise, Bias & Calibration:** 3D magnetometer hard/soft-iron ellipsoid fitting (`GL_POINTS` cloud), raw vs. bias-compensated gyro drift, and live IEEE 952 overlapping Allan deviation.
4. **Chapter 4 — Static Attitude Determination:** Black's TRIAD (Gravity vs. Mag primary), Markley's Wahba SVD with live weight slider, and Static vs. Pure Gyro disturbance lab.
5. **Chapter 5 — Filtering on Manifolds:** Mahony nonlinear complementary filter & Joan Solà's 6-DOF Error-State EKF (`ES-EKF` on $SO(3)\times\mathbb{R}^3$), online gyro-bias estimation, live $Q/R$ sliders, accel shock gating, and 3D $3\sigma$ spherical uncertainty cones demonstrating yaw unobservability.

### Track 2 — Camera2, Projective Geometry & Multi-View Vision *(Complete in v1.0.0)*
6. **Chapter 6 — Pinhole Camera, $SE(3)$ & Lens Distortion** *(Live in v0.6.0)*: 6-DOF rigid poses $SE(3)$ & twists $\mathfrak{se}(3)$, pinhole projection $P = K[R\mid\mathbf{t}]$, Brown–Conrady radial/tangential distortion with 2D Newton undistortion, interactive 2D distortion grid & 3D OpenGL frustum sandbox, and live Camera2 lab (manual focus lock, OIS toggle, and tap-to-unproject 3D rays).
7. **Chapter 7 — Planar Homographies & Normalized DLT** *(Live in v0.7.0)*: Projective plane $\mathbb{P}^2$, vanishing lines & cross-ratio invariance, Hartley isotropic normalization & $9\times 9$ DLT eigensolver, calibrated planar pose decomposition $K^{-1}H \to SE(3)$, interactive projective grid/vanishing-line sandbox, and live Camera2 freeze-frame document rectification & AR 3D cube lab.
8. **Chapter 8 — Camera Calibration (Zhang's Method & Self-Calibration)** *(Live in v0.8.0)*: Image of the Absolute Conic $\omega = K^{-\top}K^{-1}$, parallel-plane degeneracy diagnostics, Schur-complement Levenberg–Marquardt on $SO(3)$ recovering $(K, k_1, k_2)$, pure-rotation self-calibration ($H\omega^*H^\top = \omega^*$), Virtual Calibration Rig sandbox, and 3-mode Live Camera2 Lab (Any Plane, Guided Sub-Pixel Checkerboard Snap, and Targetless Shi-Tomasi + ZNCC + RANSAC Pure Rotation).
9. **Chapter 9 — Epipolar Geometry ($E, F$) & DLT Triangulation** *(Live in v0.9.0)*: Essential ($E = [\mathbf{t}]_\times R$) & Fundamental ($F = K_2^{-\top}EK_1^{-1}$) matrices, Hartley normalized 8-point algorithm with rank-2 SVD projection & Sampson RANSAC, 4-fold Essential decomposition with cheirality disambiguation, linear $4\times 4$ DLT triangulation, interactive Dual Epipolar / OpenGL 3D Stereo sandbox, and Live Stereo 3D SfM Camera2 lab reconstructing real 3D point clouds from two sidestepped phone photos.
10. **Chapter 10 — Visual-Inertial Fusion & Nonlinear Optimization on $SE(3)$** *(Live in v1.0.0)*: Nonlinear Huber IRLS PnP on $SE(3)$, Hand-Eye Camera–IMU extrinsic rotation calibration ($R_{CB}$), Forster on-manifold IMU preintegration with first-order bias Jacobians, linear VIO metric scale & gravity recovery (with constant-velocity unobservability demo), interactive PnP/VIO 3D sandbox, and Live Camera2 + 200 Hz IMU metric sidestep reconstruction lab.

## Installing on Your Android Phone (No PC Needed)

1. Open the **Releases** page of this repository and download `robotics-visual-textbook-debug.apk` from **Latest Debug APK** (or download the artifact from the latest **Actions** run).
2. Tap the downloaded `.apk` on your phone (enable *"Install unknown apps"* for your browser/Files app if prompted).
3. Open **Hardware & Diagnostics** (wrench icon on the home screen) to inspect your phone's IMU rates, OpenGL ES version, and Camera2 hardware levels.
