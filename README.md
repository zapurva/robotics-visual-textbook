# Robotics Visual Textbook

[![Android CI & APK Build](https://github.com/zapurva/robotics-visual-textbook/actions/workflows/android-ci.yml/badge.svg)](https://github.com/zapurva/robotics-visual-textbook/actions/workflows/android-ci.yml)
![Android](https://img.shields.io/badge/Android-10%2B%20(API%2029%E2%80%9335)-3DDC84?logo=android&logoColor=white)
![Kotlin](https://img.shields.io/badge/Kotlin-2.0.21-7F52FF?logo=kotlin&logoColor=white)
![OpenGL ES](https://img.shields.io/badge/OpenGL%20ES-3.0-5586A4?logo=opengl&logoColor=white)
![Zero CV/Math Deps](https://img.shields.io/badge/core--math-Zero%20External%20Deps-0EA5E9)

**Robotics Visual Textbook** is a self-contained Android application and pure-Kotlin robotics math library that turns a smartphone into an interactive state-estimation and computer-vision laboratory.

Across **10 chapters** spanning two tracks—from MEMS inertial sensor physics and $SO(3)$ Lie theory to Camera2 projective geometry and on-manifold Visual-Inertial Odometry (VIO)—every derivation in the textbook is paired directly with interactive 3D simulations and live experiments driven by the phone's real accelerometer, gyroscope, magnetometer, and camera hardware.

---

## Core Design Principles

- **Equations Tied Directly to Hardware:** Every chapter pairs offline LaTeX derivations and SVG geometry diagrams with virtual sandboxes (where you can trigger mathematical degeneracies on demand) and live labs streaming real 200 Hz IMU data and Camera2 frames.
- **Zero External Math or Computer-Vision Dependencies:** The `:core-math` module is 100% pure Kotlin JVM with zero third-party runtime dependencies—no OpenCV, Eigen, Ceres, or NDK. Direct thin SVD/QR, Jacobi eigensolvers, ES-EKF, Brown–Conrady distortion, Schur-complement Levenberg–Marquardt, 8-point RANSAC, optimal triangulation, and Forster IMU preintegration are all implemented from first principles in readable, unit-tested code.
- **100% Offline & Phone-First:** All KaTeX fonts/scripts are bundled in `app/src/main/assets/katex/`, 3D scenes render natively via custom OpenGL ES 3.0 shaders, and an in-app **Hardware & Crash Diagnostics** screen lets you inspect sensor rates, Camera2 hardware capabilities, and persisted crash stack traces directly on-device.

---

## How Each Chapter Works

Every chapter follows a consistent multi-tab workflow inside a shared lab shell:

1. **Read** — Long-form textbook prose rendered offline with KaTeX math, custom inline SVG geometric diagrams, physical intuition callouts, and interactive jump buttons that link straight to the corresponding lab tab.
2. **Simulate / Sandbox** — Deterministic virtual rigs for exploring failure modes safely: Euler gimbal lock, coning drift, linear-acceleration attitude corruption, parallel calibration planes, zero-baseline epipolar collapse, PnP gross outliers, and constant-velocity VIO scale unobservability.
3. **Live Hardware Lab** — Real-time experiments powered by Android's `SensorManager` (accelerometer, gyroscope, magnetometer, OS rotation vector) and `Camera2` (manual focus lock, OIS toggle, display-rotation-aware intrinsics, and hardware-timestamped `YUV_420_888` capture).

---

## Curriculum Overview

### Track 1 — Inertial Sensing, Lie Theory & Manifold Estimation

| Ch | Title | Tabs | Core Concepts & Live Labs |
| :-: | :--- | :--- | :--- |
| **1** | **Sensor Physics & Coordinate Frames** | `Read` · `3D Sensor Lab` | Body vs. world (ENU) frames, specific force $\mathbf{f} = R^\top(\mathbf{a} - \mathbf{g})$, angular velocity $\boldsymbol{\omega}$, geomagnetic field & dip angle, live 3D vector viewport, and 3-axis oscilloscope plots. |
| **2** | **Rotations & the $SO(3)$ Manifold** | `Read` · `Euler/SO(3)` · `π-Ball` · `Δt Coning` | Euler gimbal lock vs. $SO(3)$ exponential-map integration, Rodrigues' formula, $\mathfrak{so}(3)$ $\pi$-ball trajectory & inverse right Jacobian $J_r^{-1}$, and $\Delta t$ BCH coning-error lab. |
| **3** | **Sensor Noise, Bias & Calibration** | `Read` · `Mag Ellipsoid` · `Gyro Bias` · `Allan Dev` | 3D magnetometer hard- & soft-iron ellipsoid fitting rendered as live `GL_POINTS`, static gyro bias removal vs. raw drift, and live IEEE Std 952 overlapping Allan deviation (ARW / bias instability). |
| **4** | **Static Attitude Determination** | `Read` · `TRIAD vs SVD` · `Static vs Gyro` | Instantaneous orientation from gravity & magnetic north: Black's TRIAD (gravity-primary vs. mag-primary), Markley's Wahba SVD with live weight slider, and static vs. pure-gyro disturbance rejection. |
| **5** | **Filtering on Manifolds (ES-EKF)** | `Read` · `Filter Arena` · `Q/R & Cov` | Mahony nonlinear complementary filter vs. Joan Solà's 6-DOF Error-State EKF on $SO(3) \times \mathbb{R}^3$, online gyro-bias estimation, live $Q/R$ tuning, accel shock gating, and 3D $3\sigma$ covariance cones demonstrating yaw unobservability. |

### Track 2 — Camera2, Projective Geometry & Visual-Inertial Fusion

| Ch | Title | Tabs | Core Concepts & Live Labs |
| :-: | :--- | :--- | :--- |
| **6** | **Pinhole Camera, $SE(3)$ & Distortion** | `Read` · `Pinhole & Lens` · `Live Camera2` | Rigid poses $SE(3)$, twists $\mathfrak{se}(3)$ & adjoint $\mathrm{Ad}_T$, pinhole projection $P = K[R\mid\mathbf{t}]$, Brown–Conrady radial/tangential distortion with 2D Newton undistortion, 3D frustum sandbox, and live Camera2 lab (manual focus, OIS toggle, tap-to-unproject 3D rays). |
| **7** | **Planar Homographies & DLT** | `Read` · `Sandbox` · `Rectify & AR` | Projective plane $\mathbb{P}^2$, vanishing lines & cross-ratio invariance, Hartley isotropic normalization & $9 \times 9$ DLT eigensolver, calibrated planar pose decomposition $K^{-1}H \to SE(3)$, interactive projective grid, and live freeze-frame 4-corner document rectification & AR 3D cube projection. |
| **8** | **Camera Calibration (Zhang's Method)** | `Read` · `Virtual Rig` · `Camera2 Lab` | Image of the Absolute Conic $\omega = K^{-\top}K^{-1}$, parallel-plane degeneracy ($\kappa(V)$), Zhang §3.3 closed-form radial initializer, Nielsen-damped Schur-complement LM on $SO(3)$ recovering $(K, k_1, k_2, p_1, p_2)$, pure-rotation self-calibration ($H\omega^*H^\top = \omega^*$), and 3-mode live calibration (*Any Plane*, *Guided Sub-Pixel Checkerboard*, and *Targetless Pure Rotation*). |
| **9** | **Epipolar Geometry ($E, F$) & Triangulation** | `Read` · `Sandbox` · `Live Stereo 3D` | Essential ($E = [\mathbf{t}]_\times R$) & Fundamental ($F = K_2^{-\top}EK_1^{-1}$) matrices, Hartley normalized 8-point algorithm with rank-2 SVD projection & adaptive Sampson RANSAC, 4-fold cheirality disambiguation, linear DLT & Hartley–Zisserman §12.5 optimal triangulation, dual epipolar viewer, and live 2-photo sidestep 3D point-cloud reconstruction. |
| **10** | **Visual-Inertial Fusion & Nonlinear $SE(3)$** | `Read` · `PnP & VIO Sim` · `Live Camera+IMU` | Nonlinear Huber IRLS PnP on $SE(3)$, Hand-Eye Camera–IMU extrinsic rotation $R_{CB}$, Forster on-manifold IMU preintegration (with first-order bias Jacobians, Eq. A.9 $9 \times 9$ covariance, and optional RK2 midpoint mode), linear VIO metric scale & gravity recovery (with lever arm $\mathbf{p}_{BC}$ and constant-velocity unobservability demo), and live Camera2 + 200 Hz IMU sidestep metric reconstruction. |

---

## Architecture

The project is split into two Gradle modules: a platform-independent Kotlin JVM math core (`:core-math`) and an Android Jetpack Compose + OpenGL ES 3.0 + Camera2 application (`:app`).

```mermaid
flowchart TB
    subgraph CoreMath[":core-math (Pure Kotlin JVM — Zero External Deps)"]
        LA["LinearAlgebra (Thin SVD, QR, Jacobi Eigen)"]
        Lie["Vec3 / Mat3 / Quat / SO3 / SE3 / RotationIntegrators"]
        IMU["AllanVariance / MagnetometerCalibration / StaticAttitude / ManifoldFilters"]
        MVG["CameraModel / Homography / CameraCalibration / EpipolarGeometry / ImageFeatures"]
        VIO["VisualInertial (SE3 Huber PnP, Forster Preintegration, VIO Scale)"]
        LA --> IMU
        LA --> MVG
        Lie --> IMU
        Lie --> MVG
        MVG --> VIO
        Lie --> VIO
    end

    subgraph App[":app (Android API 29+ — Jetpack Compose)"]
        Sensors["sensors/ (ImuSensorHub, SensorSanitizer, SensorLifecycle)"]
        Cam["camera/ (Camera2Controller, CameraHardwareProfile, YUV_420_888)"]
        GL["gl/ (OpenGL ES 3.0 GlSceneRenderer, OrbitCamera, Viewport3D)"]
        Chrome["ui/components/ (Offline KaTeX Reader, CameraLabChrome, ChapterLabChrome, Plots)"]
        Chapters["ui/chapters/ (Chapter1–10 Screens, Textbook Content & ViewModels)"]
        Diag["diagnostics/ (DeviceCapabilities, CrashStore, DiagnosticsScreen)"]

        Sensors --> Chapters
        Cam --> Chapters
        GL --> Chapters
        Chrome --> Chapters
        Diag --> Chapters
    end

    CoreMath --> Sensors
    CoreMath --> Cam
    CoreMath --> GL
    CoreMath --> Chapters
```

### Repository Layout

```text
robotics-visual-textbook/
├── core-math/
│   └── src/
│       ├── main/kotlin/com/robotics/textbook/math/
│       │   ├── Vec3.kt, Mat3.kt, Quat.kt           # Core 3D algebra & Hamilton quaternions
│       │   ├── SO3.kt, SE3.kt                      # Lie groups, exp/log, Jacobians, SE(3) adjoint
│       │   ├── RotationIntegrators.kt              # Euler, quaternion, SO(3) exp & RK4 integrators
│       │   ├── LinearAlgebra.kt                    # Golub–Reinsch thin SVD, Householder QR, Jacobi eigen
│       │   ├── AllanVariance.kt                    # IEEE Std 952 overlapping Allan deviation
│       │   ├── MagnetometerCalibration.kt          # 3D hard/soft-iron ellipsoid fitting
│       │   ├── StaticAttitude.kt                   # Black's TRIAD & Markley's Wahba SVD
│       │   ├── ManifoldFilters.kt                  # Mahony complementary filter & 6-DOF ES-EKF
│       │   ├── CameraModel.kt                      # Pinhole K, Brown–Conrady distortion, Newton undistort
│       │   ├── Homography.kt                       # Hartley normalized DLT & calibrated pose decomposition
│       │   ├── ImageFeatures.kt                    # Shi-Tomasi, ZNCC matching, sub-px saddle snap, H-RANSAC
│       │   ├── CameraCalibration.kt                # Zhang IAC, §3.3 radial init, Nielsen Schur-LM, pure-rot
│       │   ├── EpipolarGeometry.kt                 # 8-pt F, Sampson RANSAC, cheirality, DLT & H&Z §12.5
│       │   └── VisualInertial.kt                   # Huber SE(3) PnP, Forster 9x9 preintegration, VIO scale
│       └── test/kotlin/com/robotics/textbook/math/ # 93 JUnit tests covering all Track 1 & 2 math
├── app/
│   ├── build.gradle.kts                            # minSdk 29, targetSdk 35, Compose BOM, R8 release shrink
│   ├── proguard-rules.pro                          # Keep rules for @JavascriptInterface & ViewModels
│   └── src/
│       ├── main/
│       │   ├── AndroidManifest.xml                 # Optional camera/autofocus, GLES 3.0, high-rate sensors
│       │   ├── assets/katex/                       # Bundled offline KaTeX JS, CSS & WOFF2 math fonts
│       │   └── kotlin/com/robotics/textbook/
│       │       ├── camera/                         # Camera2Controller (4-orient crop/K/R_CB, YUV capture)
│       │       ├── sensors/                        # ImuSensorHub (200 Hz IMU), SensorSanitizer, lifecycle
│       │       ├── gl/                             # OpenGL ES 3.0 renderer (frustums, trails, clouds, cones)
│       │       ├── diagnostics/                    # DeviceCapabilities, CrashStore, DiagnosticsScreen
│       │       └── ui/
│       │           ├── chapters/                   # Chapter1–10Screen, Chapter1–10Content, ViewModels
│       │           ├── components/                 # TextbookReader, CameraLabChrome, ChapterLabChrome, Plots
│       │           ├── home/                       # HomeScreen & chapter navigation
│       │           └── theme/                      # LabColors, LabIcons, FormatUtils
│       └── test/kotlin/com/robotics/textbook/      # SensorSanitizer & 4-rotation CameraHardwareProfile tests
└── .github/workflows/android-ci.yml                # Unit tests, Android Lint, Debug APK & rolling release
```

---

## Pure-Kotlin Math Library (`:core-math`)

`:core-math` compiles as a standalone Kotlin JVM library (`kotlin("jvm")`, JDK 21) with zero Android dependencies, making it straightforward to inspect, test, or reuse outside the app.

### Key Mathematical Conventions

- **World & Body Frames:** Right-handed **ENU** world frame (+X East, +Y North, +Z Up) and Android hardware body frame (+X Right, +Y Up along screen, +Z Out of screen); specific force at rest reads $\mathbf{f}_B = R_{WB}^\top(-\mathbf{g}_W) \approx [0, 0, +9.81]^\top\ \text{m/s}^2$.
- **Quaternions & $SO(3)$:** Hamilton unit quaternions (`Quat(w, x, y, z)`) with right-handed active rotations $R_{WB} \in SO(3)$, Rodrigues exponential/logarithm maps, and Solà's right/left Jacobians $J_r(\boldsymbol{\phi}), J_r^{-1}(\boldsymbol{\phi})$.
- **Error-State EKF:** 6-DOF error state $\delta\mathbf{x} = [\delta\boldsymbol{\theta}^\top, \delta\mathbf{b}_g^\top]^\top$ on $SO(3) \times \mathbb{R}^3$ with Joseph-form covariance updates, exact tangent-space reset Jacobian $G = \operatorname{diag}(J_r(\delta\boldsymbol{\theta}), I)$, linear-acceleration shock gating, and tilt-decoupled 1D ENU yaw magnetometer updates.
- **Rigid Poses $SE(3)$:** Twist ordering $\boldsymbol{\xi} = [\boldsymbol{\rho}; \boldsymbol{\phi}] \in \mathbb{R}^6$ (translational part first, rotational part second), with closed-form `exp`/`log`, left Jacobian $V(\boldsymbol{\phi})$, and $6 \times 6$ adjoint $\mathrm{Ad}_T$.
- **Camera & Distortion:** OpenCV/standard pinhole camera frame (+X Right, +Y Down, +Z Forward along optical axis), Brown–Conrady $(k_1, k_2, p_1, p_2, k_3)$ radial/tangential distortion, and exact 4-orientation (`0°, 90°, 180°, 270°`) transforms between raw sensor pixels, center-cropped display coordinates, and the IMU body frame ($R_{CB}$).
- **Forster IMU Preintegration:** On-manifold $(\Delta\tilde{R}_{ij}, \Delta\tilde{\mathbf{v}}_{ij}, \Delta\tilde{\mathbf{p}}_{ij})$ with analytical first-order bias Jacobians, Forster (2017) Eq. A.9 $9 \times 9$ noise covariance propagation, optional RK2 midpoint integration, and camera–IMU lever-arm support ($\mathbf{p}_{BC}$).

---

## Getting Started

### Option 1: Install on Your Android Phone (No PC Needed)

1. Open the [**Releases**](https://github.com/zapurva/robotics-visual-textbook/releases) page and download `robotics-visual-textbook-debug.apk` from **Latest Debug APK** (or grab the artifact from the latest [**Actions**](https://github.com/zapurva/robotics-visual-textbook/actions/workflows/android-ci.yml) run).
2. Tap the downloaded `.apk` on your Android phone (enable *"Install unknown apps"* for your browser or Files app if prompted).
3. Launch the app and open **Hardware & Diagnostics** (wrench icon in the top bar) to verify your device's IMU rates, OpenGL ES version, and Camera2 hardware level.

### Option 2: Build & Run from Source

#### Prerequisites
- **JDK 21** (Temurin / OpenJDK 21)
- **Android SDK** with Platform 35 (`compileSdk = 35`, `targetSdk = 35`, `minSdk = 29`)
- An Android 10+ physical device is strongly recommended for the live IMU and Camera2 labs (emulators can run all Read tabs and virtual Sandboxes).

#### Common Gradle Commands

```bash
# Run all 99 unit tests (:core-math + :app)
./gradlew :core-math:test :app:testDebugUnitTest

# Run Android Lint checks
./gradlew :app:lintDebug

# Build debug APK (app/build/outputs/apk/debug/app-debug.apk)
./gradlew :app:assembleDebug

# Build R8-minified, resource-shrunk release APK
./gradlew :app:assembleRelease
```

---

## Device Requirements, Permissions & Diagnostics

| Capability | Requirement | Notes |
| :--- | :--- | :--- |
| **Android OS** | Android 10+ (API 29) | Built against API 35 (`compileSdk = 35`, `targetSdk = 35`). |
| **Graphics** | OpenGL ES 3.0 (required) | Drives interactive 3D frames, $SO(3)$ trajectories, ellipsoid clouds, frustums, and 3D point clouds. |
| **IMU Sensors** | Accel + Gyro (Mag optional) | Uses `HIGH_SAMPLING_RATE_SENSORS` for ~200 Hz IMU preintegration where hardware allows; chapters gracefully indicate missing sensors. |
| **Camera** | Camera2 (`required="false"`) | Declared optional alongside `camera.autofocus`; runtime permission requested only when entering live Camera2 labs. |

### Built-In Hardware & Crash Diagnostics
Tap the wrench icon on the home screen to inspect:
- Available IMU channels, vendor names, max sampling frequencies, and hardware timestamp sources.
- Back/front Camera2 hardware levels (`LEGACY`, `LIMITED`, `FULL`, `LEVEL_3`), manual focus & OIS capabilities, and `SENSOR_INFO_TIMESTAMP_SOURCE_REALTIME` sync status for VIO.
- OpenGL ES renderer details and any persisted uncaught crash reports captured by `CrashStore` (with one-tap copy/clear).

---

## Testing & Continuous Integration

- **Unit Test Suite (99 tests):**
  - **`:core-math` (93 tests):** `SO3Test`, `QuatTest`, `RotationIntegratorsTest`, `LinearAlgebraTest`, `CalibrationAndNoiseTest`, `StaticAttitudeTest`, `ManifoldFiltersTest`, `ProjectiveGeometryTest`, `HomographyTest`, `CameraCalibrationTest`, `EpipolarGeometryTest`, and `VisualInertialTest`.
  - **`:app` (6 tests):** `SensorSanitizerTest` (non-finite / spike filtering) and `CameraHardwareProfileTest` (intrinsics, tangential distortion, and invariant $R_{CB}$ consistency across all four display rotations `0°, 90°, 180°, 270°`).
- **GitHub Actions CI (`.github/workflows/android-ci.yml`):** Every push to `main`/`feat/**` and pull request to `main` executes `:core-math:test`, `:app:testDebugUnitTest`, `:app:lintDebug`, and `:app:assembleDebug`. Merges to `main` automatically publish an updated `robotics-visual-textbook-debug.apk` to the rolling `latest-debug` GitHub Pre-Release.

---

## References & Attribution

The derivations in the textbook and the solvers in `:core-math` closely follow standard robotics and computer-vision literature:

- **J. Solà**, *Quaternion kinematics for the error-state Kalman filter*, arXiv:1711.02508 (2017).
- **J. Solà, J. Deray, D. Atchuthan**, *A micro Lie theory for state estimation in robotics*, arXiv:1812.01537 (2018).
- **C. Forster, L. Carlone, F. Dellaert, D. Scaramuzza**, *On-Manifold Preintegration for Real-Time Visual-Inertial Odometry*, IEEE Trans. Robotics 33(1), 2017.
- **R. Hartley & A. Zisserman**, *Multiple View Geometry in Computer Vision* (2nd ed.), Cambridge University Press, 2004.
- **Z. Zhang**, *A Flexible New Technique for Camera Calibration*, IEEE TPAMI 22(11), 2000.
- **T. D. Barfoot**, *State Estimation for Robotics*, Cambridge University Press, 2017.
- **R. Mahony, T. Hamel, J.-M. Pflimlin**, *Nonlinear Complementary Filters on the Special Orthogonal Group*, IEEE TAC 53(5), 2008.
- **F. L. Markley**, *Attitude Determination Using Vector Observations and the Singular Value Decomposition*, J. Astronautical Sciences 36(3), 1988; **H. D. Black**, *A Passive System for Determining the Attitude of a Satellite*, AIAA Journal 2(7), 1964.
- **IEEE Std 952-1997**, *IEEE Standard Specification Format Guide and Test Procedure for Single-Axis Interferometric Fiber Optic Gyros* (Overlapping Allan Variance).
- **R. Y. Tsai & R. K. Lenz**, *A New Technique for Fully Autonomous and Efficient 3D Robotics Hand/Eye Calibration*, IEEE Trans. Robotics & Automation 5(3), 1989.
- **H. B. Nielsen**, *Damping Parameter in Marquardt's Method*, Technical Report IMM-REP-1999-05, DTU, 1999.

### Third-Party Assets
- Offline mathematical typesetting is powered by [**KaTeX**](https://katex.org/) (MIT License; license included in `app/src/main/assets/katex/LICENSE`).
