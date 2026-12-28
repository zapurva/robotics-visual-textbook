package com.robotics.textbook.ui.chapters

import com.robotics.textbook.ui.components.CalloutKind
import com.robotics.textbook.ui.components.DerivationStep
import com.robotics.textbook.ui.components.NotationItem
import com.robotics.textbook.ui.components.SelfCheckQuestion
import com.robotics.textbook.ui.components.TextbookBlock
import com.robotics.textbook.ui.components.TextbookChapter

private val VIO_FACTOR_GRAPH_SVG = """
<svg viewBox="0 0 360 175" xmlns="http://www.w3.org/2000/svg">
  <rect x="0" y="0" width="360" height="175" fill="#0B101B" rx="8"/>
  <!-- 3D Landmarks row at top -->
  <circle cx="95" cy="28" r="5" fill="#10B981"/>
  <text x="86" y="17" fill="#10B981" font-size="9" font-family="monospace">X₁</text>
  <circle cx="180" cy="22" r="5" fill="#10B981"/>
  <text x="171" y="13" fill="#10B981" font-size="9" font-family="monospace">X₂</text>
  <circle cx="265" cy="28" r="5" fill="#10B981"/>
  <text x="256" y="17" fill="#10B981" font-size="9" font-family="monospace">X₃</text>

  <!-- Visual reprojection factor edges (Huber PnP / BA) -->
  <line x1="65" y1="108" x2="95" y2="28" stroke="#38BDF8" stroke-width="1.3" stroke-dasharray="3,2"/>
  <line x1="65" y1="108" x2="180" y2="22" stroke="#38BDF8" stroke-width="1.3" stroke-dasharray="3,2"/>
  <line x1="180" y1="108" x2="95" y2="28" stroke="#38BDF8" stroke-width="1.3" stroke-dasharray="3,2"/>
  <line x1="180" y1="108" x2="180" y2="22" stroke="#38BDF8" stroke-width="1.3" stroke-dasharray="3,2"/>
  <line x1="180" y1="108" x2="265" y2="28" stroke="#38BDF8" stroke-width="1.3" stroke-dasharray="3,2"/>
  <line x1="295" y1="108" x2="180" y2="22" stroke="#38BDF8" stroke-width="1.3" stroke-dasharray="3,2"/>
  <line x1="295" y1="108" x2="265" y2="28" stroke="#38BDF8" stroke-width="1.3" stroke-dasharray="3,2"/>
  <text x="12" y="65" fill="#38BDF8" font-size="9" font-family="monospace">Visual</text>
  <text x="12" y="76" fill="#38BDF8" font-size="9" font-family="monospace">Huber PnP</text>

  <!-- Keyframe state nodes (T_k, v_k, b_k) -->
  <circle cx="65" cy="108" r="15" fill="rgba(56,189,248,0.18)" stroke="#38BDF8" stroke-width="1.8"/>
  <text x="53" y="112" fill="#F8FAFC" font-size="10.5" font-family="monospace">x₀</text>
  <circle cx="180" cy="108" r="15" fill="rgba(56,189,248,0.18)" stroke="#38BDF8" stroke-width="1.8"/>
  <text x="168" y="112" fill="#F8FAFC" font-size="10.5" font-family="monospace">x₁</text>
  <circle cx="295" cy="108" r="15" fill="rgba(56,189,248,0.18)" stroke="#38BDF8" stroke-width="1.8"/>
  <text x="283" y="112" fill="#F8FAFC" font-size="10.5" font-family="monospace">x₂</text>

  <!-- Preintegrated IMU factors between keyframes -->
  <line x1="80" y1="108" x2="165" y2="108" stroke="#FBBF24" stroke-width="2.4"/>
  <rect x="103" y="99" width="38" height="18" rx="4" fill="#1E293B" stroke="#FBBF24" stroke-width="1.3"/>
  <text x="108" y="111" fill="#FBBF24" font-size="9" font-family="monospace">ΔR,v,p</text>

  <line x1="195" y1="108" x2="280" y2="108" stroke="#FBBF24" stroke-width="2.4"/>
  <rect x="218" y="99" width="38" height="18" rx="4" fill="#1E293B" stroke="#FBBF24" stroke-width="1.3"/>
  <text x="223" y="111" fill="#FBBF24" font-size="9" font-family="monospace">ΔR,v,p</text>

  <!-- High-rate IMU packet ticks underneath -->
  <text x="180" y="138" text-anchor="middle" fill="#FBBF24" font-size="8.5" font-family="monospace">|||||| 200 Hz IMU Preintegration ||||||</text>
  <text x="180" y="161" text-anchor="middle" fill="#CBD5E1" font-size="8.5" font-family="monospace">Vision gives sharp geometry • IMU gives metric scale s &amp; g_W</text>
</svg>
""".trimIndent()

private val HAND_EYE_SVG = """
<svg viewBox="0 0 360 155" xmlns="http://www.w3.org/2000/svg">
  <rect x="0" y="0" width="360" height="155" fill="#0B101B" rx="8"/>
  <!-- Smartphone outline (portrait) -->
  <rect x="24" y="18" width="92" height="120" rx="10" fill="#111827" stroke="#475569" stroke-width="1.8"/>
  <circle cx="64" cy="36" r="5.5" fill="#0F172A" stroke="#38BDF8" stroke-width="1.6"/>
  <!-- Camera Frame {C} near lens with labeled axes -->
  <line x1="64" y1="36" x2="90" y2="36" stroke="#38BDF8" stroke-width="1.6"/>
  <text x="92" y="39" fill="#38BDF8" font-size="8" font-family="monospace">X_C</text>
  <line x1="64" y1="36" x2="64" y2="54" stroke="#38BDF8" stroke-width="1.6"/>
  <text x="68" y="55" fill="#38BDF8" font-size="8" font-family="monospace">Y_C</text>
  <text x="30" y="32" fill="#38BDF8" font-size="8" font-family="monospace">Cam {C}</text>

  <!-- IMU Frame {B} in center (kept neatly inside bezel) -->
  <circle cx="64" cy="92" r="3" fill="#FBBF24"/>
  <line x1="64" y1="92" x2="94" y2="92" stroke="#F43F5E" stroke-width="2"/>
  <text x="96" y="95" fill="#F43F5E" font-size="8" font-family="monospace">X_B</text>
  <line x1="64" y1="92" x2="64" y2="66" stroke="#10B981" stroke-width="2"/>
  <text x="68" y="72" fill="#10B981" font-size="8" font-family="monospace">Y_B</text>
  <text x="70" y="114" text-anchor="middle" fill="#FBBF24" font-size="8.5" font-family="monospace">IMU {B}</text>
  <text x="70" y="126" text-anchor="middle" fill="#94A3B8" font-size="8" font-family="monospace">(+Z_B out)</text>

  <!-- Hand-Eye equation box on right -->
  <rect x="130" y="18" width="216" height="120" rx="8" fill="#0F172A" stroke="#334155" stroke-width="1.2"/>
  <text x="142" y="40" fill="#38BDF8" font-size="10.5" font-family="monospace" font-weight="bold">Hand-Eye Extrinsics R_CB</text>
  <text x="142" y="62" fill="#F8FAFC" font-size="10.5" font-family="monospace">ΔR_C · R_CB = R_CB · ΔR_B</text>
  <text x="142" y="84" fill="#FBBF24" font-size="10" font-family="monospace">Log(ΔR_C) = R_CB · Log(ΔR_B)</text>
  <text x="142" y="106" fill="#10B981" font-size="9.5" font-family="monospace">Solved via Ch 4 Wahba SVD!</text>
  <text x="142" y="125" fill="#94A3B8" font-size="9" font-family="monospace">Portrait Back: diag(1,−1,−1)</text>
</svg>
""".trimIndent()

val CHAPTER_10_TEXTBOOK = TextbookChapter(
    number = 10,
    title = "Visual-Inertial Fusion & Nonlinear Optimization on SE(3)",
    subtitle = "The capstone synthesis of Track 1 (IMU + Lie theory) and Track 2 (Camera2 + projective geometry): nonlinear Huber PnP on SE(3), Camera–IMU hand-eye calibration, Forster on-manifold IMU preintegration, and monocular metric scale & gravity recovery.",
    prerequisites = "Chapters 1–5 (IMU physics, SO(3) Exp/Log & Jacobians, Wahba SVD, biases) and Chapters 6–9 (SE(3), pinhole K, Essential matrix E, DLT triangulation).",
    notation = listOf(
        NotationItem("""\delta\boldsymbol{\xi} = [\delta\boldsymbol{\rho};\,\delta\boldsymbol{\phi}] \in \mathbb{R}^6""", """Left-multiplicative \(\mathfrak{se}(3)\) pose increment updating \(T_{CW} \leftarrow \mathrm{Exp}(\delta\boldsymbol{\xi})\,T_{CW} = \exp([\delta\boldsymbol{\xi}]_\wedge)\,T_{CW}\)."""),
        NotationItem("""\rho_\delta(e)""", """**Huber robust M-estimator** transitioning from quadratic \(L_2\) to linear \(L_1\) above residual threshold \(\delta\)."""),
        NotationItem("""R_{CB} \in SO(3)""", """**Camera–IMU extrinsic rotation** mapping body-frame vectors into camera frame: \(\mathbf{v}_C = R_{CB}\mathbf{v}_B\)."""),
        NotationItem("""(\Delta\tilde{R}_{ij},\,\Delta\tilde{\mathbf{v}}_{ij},\,\Delta\tilde{\mathbf{p}}_{ij})""", """**Forster preintegrated IMU factor** summarizing hundreds of high-rate IMU samples in Keyframe \(i\)'s local frame."""),
        NotationItem("""J^R_{b_g},\, J^v_{b_a},\, J^p_{b_a}""", """First-order **bias Jacobians** enabling \(O(1)\) bias updates without re-integrating raw IMU packets."""),
        NotationItem("""s > 0,\; \mathbf{g}_W""", """Monocular **metric scale factor** (meters per SfM unit) and world-frame **gravity vector** (\(\|\mathbf{g}_W\| \approx 9.81\)).""")
    ),
    blocks = listOf(
        // 10.1
        TextbookBlock.Heading("10.1", "Why Visual-Inertial Odometry? Completing the Robotics Loop"),
        TextbookBlock.Prose(
            """Look back at the two fundamental limitations you discovered across Track 1 and Track 2:
• **Pure IMU (Chapters 1–5):** Measures true metric acceleration in \(\text{m/s}^2\) and gravity direction at 200–400 Hz with zero motion blur—yet double-integrating noisy, biased accelerometers drifts meters in seconds!
• **Pure Monocular Vision (Chapters 6–9):** Recovers crisp relative camera geometry and 3D landmarks with millimeter-level repeatability—yet **cannot observe metric scale \(s\)** (Chapter 9), loses track during fast whip pans, and doesn't know which way is "up"!

Fusing both sensors into a **Visual-Inertial Odometry (VIO)** factor graph creates a system strictly greater than the sum of its parts: high-rate IMU preintegration bridges fast motions and supplies **metric scale \(s\)** plus **gravity alignment \(\mathbf{g}_W\)**, while visual PnP / reprojection factors pin down position and velocity drift continuously."""
        ),
        TextbookBlock.Diagram(
            svg = VIO_FACTOR_GRAPH_SVG,
            caption = "A Visual-Inertial factor graph couples keyframe states xₖ = (Tₖ, vₖ, bₖ) via Forster preintegrated IMU factors (amber) and robust visual reprojection factors to 3D landmarks (cyan/green)."
        ),

        // 10.2
        TextbookBlock.Heading("10.2", "Nonlinear PnP on SE(3) & Huber Robust Optimization"),
        TextbookBlock.Prose(
            """Once we have a map of 3D landmarks \(\{\mathbf{P}_i \in \mathbb{R}^3\}\) (from Chapter 9 triangulation or a known 3D object) and their 2D pixel detections \(\{\mathbf{u}_i\}\) in a new frame, **Perspective-n-Point (PnP)** finds the camera pose \(T_{CW} \in SE(3)\) minimizing pixel reprojection error.

Just as Chapter 8 avoided Euler-angle singularities with \(\mathfrak{so}(3)\) tangent updates, modern SLAM engines (ORB-SLAM3, VINS-Mono, GTSAM) optimize directly on the **\(SE(3)\) Lie group** via **left-multiplicative** camera-frame twist increments \(T_{CW} \leftarrow \mathrm{Exp}(\delta\boldsymbol{\xi})\,T_{CW} = \exp([\delta\boldsymbol{\xi}]_\wedge)\,T_{CW}\) (whereas Track 1's ES-EKF used right-multiplicative body-frame perturbations \(R \leftarrow R\,\mathrm{Exp}(\delta\boldsymbol{\theta})\); acting on the left perturbs camera-frame points \(\mathbf{p}_c = T_{CW}\mathbf{P}_i\) directly and yields a crisp camera-frame Jacobian!). Crucially, real feature matchers always contain 5–30% false matches (**outliers**). Ordinary \(L_2\) least squares squares those outliers and drags the estimated camera pose wildly off-target; replacing \(\frac{1}{2}e^2\) with a **Huber M-estimator** down-weights any residual \(e_i > \delta\) via Iteratively Reweighted Least Squares (IRLS) weight \(w_i = \delta / e_i\):"""
        ),
        TextbookBlock.Equation(
            latex = """\min_{T_{CW}\in SE(3)} \sum_{i=1}^N \rho_\delta\!\left(\left\|\pi(T_{CW}\mathbf{P}_i) - \mathbf{u}_i\right\|_2\right), \qquad \left(\sum_i w_i J_i^\top J_i + \mu D\right)\delta\boldsymbol{\xi} = -\sum_i w_i J_i^\top \mathbf{r}_i""",
            caption = """Robust Huber Levenberg–Marquardt on \(SE(3)\) with diagonal scaling matrix \(D = \mathrm{diag}(\max(H_{rr}, 10^{-6}))\) (Marquardt 1963): one \(6\times 6\) linear solve per iteration."""
        ),
        TextbookBlock.Derivation(
            title = "Derive the Exact 2×6 Analytical SE(3) PnP Jacobian",
            steps = listOf(
                DerivationStep(
                    prose = """**1. Perturb the camera-frame 3D point \(\mathbf{p}_c = T_{CW}\mathbf{P}_i = (X, Y, Z)^\top\):** Applying a left twist \(\mathrm{Exp}(\delta\boldsymbol{\xi}) = \exp([\delta\boldsymbol{\xi}]_\wedge) \approx I + \begin{bmatrix}[\delta\boldsymbol{\phi}]_\times & \delta\boldsymbol{\rho} \\ \mathbf{0}^\top & 0\end{bmatrix}\) yields:""",
                    equationLatex = """\delta\mathbf{p}_c = \delta\boldsymbol{\rho} + \delta\boldsymbol{\phi} \times \mathbf{p}_c = \begin{bmatrix} I_3 & -[\mathbf{p}_c]_\times \end{bmatrix} \begin{bmatrix} \delta\boldsymbol{\rho} \\ \delta\boldsymbol{\phi} \end{bmatrix}"""
                ),
                DerivationStep(
                    prose = """**2. Chain rule with pinhole projection \(\pi(\mathbf{p}_c) = (f_x X/Z + c_x,\; f_y Y/Z + c_y)\):** Multiplying \(\frac{\partial \pi}{\partial \mathbf{p}_c}\) by \([I_3 \mid -[\mathbf{p}_c]_\times]\) yields the celebrated closed-form \(2\times 6\) PnP Jacobian:""",
                    equationLatex = """J_i = \begin{bmatrix} \frac{f_x}{Z} & 0 & -\frac{f_x X}{Z^2} & -\frac{f_x X Y}{Z^2} & f_x + \frac{f_x X^2}{Z^2} & -\frac{f_x Y}{Z} \\ 0 & \frac{f_y}{Z} & -\frac{f_y Y}{Z^2} & -f_y - \frac{f_y Y^2}{Z^2} & \frac{f_y X Y}{Z^2} & \frac{f_y X}{Z} \end{bmatrix}"""
                )
            )
        ),

        // 10.3
        TextbookBlock.Heading("10.3", "Camera–IMU Hand-Eye Extrinsics & Forster Preintegration"),
        TextbookBlock.Prose(
            """Before fusing camera and IMU data, both sensors must speak the **same coordinate frame** via the rigid extrinsic rotation \(R_{CB} \in SO(3)\) and camera–IMU lever arm \(\mathbf{p}_{BC} \in \mathbb{R}^3\) (mapping \(\mathbf{p}_{WC} = \mathbf{p}_{WB} + R_{WB}\mathbf{p}_{BC}\)). Across any motion interval \(k\), the camera's visual relative rotation \(\Delta R_{C,k}\) and the IMU's integrated body rotation \(\Delta R_{B,k}\) obey the Hand-Eye similarity law \(\Delta R_{C,k} R_{CB} = R_{CB} \Delta R_{B,k}\) (Tsai & Lenz 1989). Taking Solà's capitalized vectorized logarithm \(\mathrm{Log}: SO(3) \to \mathbb{R}^3\) (Chapter 2) reduces hand-eye calibration directly to **Chapter 4's Wahba SVD problem**: \(\mathrm{Log}(\Delta R_{C,k}) = R_{CB}\,\mathrm{Log}(\Delta R_{B,k})\)—which by Tsai–Lenz requires rotations about **at least two non-collinear axes** so rotation about a single axis cannot remain unobservable!"""
        ),
        TextbookBlock.Diagram(
            svg = HAND_EYE_SVG,
            caption = "Android portrait Camera {C} vs. IMU Body {B} axes and the Hand-Eye rotation alignment equation solved directly via Chapter 4's Markley SVD."
        ),
        TextbookBlock.Prose(
            """Next, how do we fuse 200–400 Hz IMU packets with 10–30 Hz visual keyframes without re-integrating thousands of samples every time an optimizer adjusts pose \(R_i\) or bias \(\mathbf{b}\)? **Forster et al. (2017) On-Manifold Preintegration** integrates gyro \(\tilde{\boldsymbol{\omega}} - \bar{\mathbf{b}}_g\) and specific force \(\tilde{\mathbf{f}} - \bar{\mathbf{b}}_a\) strictly inside **Keyframe \(i\)'s local body frame**, propagating three pose-independent relative increments \((\Delta\tilde{R}_{ij}, \Delta\tilde{\mathbf{v}}_{ij}, \Delta\tilde{\mathbf{p}}_{ij})\), a \(9\times 9\) noise covariance \(\Sigma_{ij}\) via \(\Sigma_{k+1} = A_k \Sigma_k A_k^\top + B_k \Sigma_\eta B_k^\top\) (Forster Eq. A.9), and exact first-order **bias Jacobians**:"""
        ),
        TextbookBlock.Equation(
            latex = """\begin{aligned} \Delta\tilde{R}_{ij}(\mathbf{b}_g) &\approx \Delta\tilde{R}_{ij}(\bar{\mathbf{b}}_g)\,\mathrm{Exp}\!\left(J^R_{b_g}\delta\mathbf{b}_g\right) \\ \Delta\tilde{\mathbf{v}}_{ij}(\mathbf{b}) &\approx \Delta\tilde{\mathbf{v}}_{ij}(\bar{\mathbf{b}}) + J^v_{b_g}\delta\mathbf{b}_g + J^v_{b_a}\delta\mathbf{b}_a \\ \Delta\tilde{\mathbf{p}}_{ij}(\mathbf{b}) &\approx \Delta\tilde{\mathbf{p}}_{ij}(\bar{\mathbf{b}}) + J^p_{b_g}\delta\mathbf{b}_g + J^p_{b_a}\delta\mathbf{b}_a \end{aligned}""",
            caption = """Complete \(O(1)\) first-order bias corrections (Forster et al. 2017, Eq. 44) using Solà's capitalized \(\mathrm{Exp}\) map: when biases change during optimization, zero raw IMU re-integration is required!"""
        ),

        // 10.4
        TextbookBlock.Heading("10.4", "Metric Scale & Gravity Recovery (Linear VIO Initialization)"),
        TextbookBlock.Prose(
            """We can now finally solve Chapter 9's cliffhanger! Suppose monocular vision recovers unitless camera positions \(\bar{\mathbf{p}}_k\) (true metric body position \(\mathbf{p}_{WB_k} = s\,\bar{\mathbf{p}}_k - R_{WB_k}\mathbf{p}_{BC}\), with lever arm \(\mathbf{p}_{BC} \approx \mathbf{0}\) on compact phones or compensated explicitly via \((R_{WB_{k+1}} - R_{WB_k})\mathbf{p}_{BC}\)) and body orientations \(R_{WB_k} = R_{WC_k} R_{CB}\) across keyframes \(k = 0 \dots N-1\). Substituting Forster's preintegrated measurements between keyframes \(k\) and \(k+1\) into Newtonian kinematics (Martinelli 2012; Qin et al. 2018, VINS-Mono) gives two equations that are **strictly linear** in the velocities \(\mathbf{v}_k\), the unknown gravity vector \(\mathbf{g}_W \in \mathbb{R}^3\), and the **monocular metric scale \(s > 0\)**:"""
        ),
        TextbookBlock.Equation(
            latex = """s\,(\bar{\mathbf{p}}_{k+1} - \bar{\mathbf{p}}_k) - \mathbf{v}_k \Delta t_k - \frac{1}{2}\mathbf{g}_W \Delta t_k^2 = R_{WB_k}\,\Delta\tilde{\mathbf{p}}_{k,k+1} + (R_{WB_{k+1}} - R_{WB_k})\mathbf{p}_{BC}, \qquad \mathbf{v}_{k+1} - \mathbf{v}_k - \mathbf{g}_W \Delta t_k = R_{WB_k}\,\Delta\tilde{\mathbf{v}}_{k,k+1}""",
            caption = """VINS-Mono (Qin et al. 2018) / Martinelli (2012) linear visual-inertial alignment: 100% closed-form linear least squares recovering metric scale \(s\) (meters/unit) AND gravity vector \(\mathbf{g}_W\) simultaneously!"""
        ),
        TextbookBlock.Derivation(
            title = "Observability Theorem: Why Constant-Velocity Motion Makes Scale Unobservable",
            steps = listOf(
                DerivationStep(
                    prose = """**1. Count equations vs. unknowns:** Across \(N\) keyframes (\(N-1\) intervals), eliminating the uncoupled terminal velocity \(\mathbf{v}_{N-1}\) leaves \(3(N-1)\) velocities + \(3\) gravity components + \(1\) scale \(s\) = \(3N+1\) unknowns against \(6N-9\) linear equations. Thus **\(N \ge 4\) keyframes** determine \((s, \mathbf{g}_W, \mathbf{v}_k)\) without any prior (or **\(N \ge 3\)** if \(\mathbf{g}_W\) is measured during a stationary hold at Keyframe 0!)."""
                ),
                DerivationStep(
                    prose = """**2. Constant-Velocity Nullspace (Martinelli 2012):** Suppose the camera translates at constant velocity \(\mathbf{v}_0 = \mathbf{v}_1 = \dots = \mathbf{v}\) with zero linear acceleration (\(\mathbf{a}_W = \mathbf{0}\)) and collocated IMU (\(\mathbf{p}_{BC} = \mathbf{0}\)). Then the accelerometer senses only rotated gravity \(\mathbf{f}_B(t) = -R_{WB}(t)^\top \mathbf{g}_W\), so the preintegrated terms equal \(R_{WB_k}\Delta\tilde{\mathbf{v}}_{k,k+1} = -\mathbf{g}_W \Delta t_k\) and \(R_{WB_k}\Delta\tilde{\mathbf{p}}_{k,k+1} = -\frac{1}{2}\mathbf{g}_W \Delta t_k^2\)—**canceling gravity identically on both sides**! Since \(\bar{\mathbf{p}}_{k+1}-\bar{\mathbf{p}}_k = (\mathbf{v}/s)\Delta t_k\), scaling \((s, \mathbf{v}_0, \dots, \mathbf{v}_{N-2}) \mapsto (\alpha s, \alpha \mathbf{v}_0, \dots, \alpha \mathbf{v}_{N-2})\) leaves every single equation satisfied:""",
                    equationLatex = """R_{WB_k}\Delta\tilde{\mathbf{p}}_k = -\tfrac{1}{2}\mathbf{g}_W\Delta t_k^2 \implies (\alpha s)\,\Delta\bar{\mathbf{p}}_k - (\alpha \mathbf{v}_k)\,\Delta t_k = \mathbf{0} \implies \mathrm{null}(A) \neq \{\mathbf{0}\}"""
                ),
                DerivationStep(
                    prose = """**Takeaway:** A monocular VIO robot **must accelerate** (start from rest, curve, or zig-zag) to excite the accelerometer beyond gravity and make metric scale \(s\) observable!"""
                )
            )
        ),
        TextbookBlock.LabCheckpoint(
            title = "Test Huber SE(3) PnP & Trigger Constant-Velocity Scale Unobservability",
            prompt = """Open the **PnP & VIO Sim** tab!
• In **SE(3) Huber PnP**: crank **Outliers** to 25% and compare **L2** (pulled off-target in red) vs **Huber IRLS** (locked onto ground truth in green) in OpenGL 3D!
• In **VIO Scale Sim**: dial **Trajectory Acceleration** down to `0.0 m/s²` to witness Martinelli's theorem live as `κ(A)` explodes and metric scale becomes unobservable, then excite acceleration to recover exact `s` and `‖g‖ = 9.81 m/s²`!""",
            buttonLabel = "Launch PnP & VIO Sim",
            targetLabKey = "sandbox"
        ),
        TextbookBlock.Callout(
            kind = CalloutKind.HARDWARE,
            title = "Live Smartphone Capstone: Real Camera2 + 200 Hz IMU Fusion",
            body = """In the **Live Camera+IMU** tab, your phone streams both `ImuSensorHub` (200 Hz gyroscope + accelerometer ring buffer) and `Camera2Controller` (YUV `ImageReader` with hardware `SENSOR_TIMESTAMP`) simultaneously:
1. Aim at a textured 3D desk/room and tap **Start 1.6s Live VIO Sidestep Capture**: hold steady during the automatic **0.3 s** resting-gravity hold (locks **KF0** & measures \(\mathbf{g}_W\)).
2. Smoothly **sidestep & accelerate 25–40 cm sideways** over **1.6 s**: the app captures **KF1 (mid)** and **KF2 (end)** with hardware frame timestamps, preintegrates IMU samples strictly over \([t_{\text{KF0}}, t_{\text{KF1}}]\) and \([t_{\text{KF1}}, t_{\text{KF2}}]\), runs 8-Point RANSAC + Cheirality + Huber SE(3) PnP, compares **Visual vs. IMU rotations** via \(R_{CB}\), and solves the linear VIO system via Householder QR to estimate your **actual sidestep distance in centimeters** and render a **gravity-aligned metric 3D cloud**!"""
        ),
        TextbookBlock.LabCheckpoint(
            title = "Run Full Live Visual-Inertial Metric Scale Recovery on Your Phone",
            prompt = """Launch the **Live Camera+IMU** capstone lab! Sidestep your phone 25–40 cm sideways to fuse live Camera2 frames with 200 Hz Forster IMU preintegration and measure your real displacement in centimeters!""",
            buttonLabel = "Launch Live Camera+IMU Lab",
            targetLabKey = "live_vio"
        )
    ),
    selfChecks = listOf(
        SelfCheckQuestion(
            question = """Why does Forster IMU preintegration integrate gyro and accelerometer readings in Keyframe \(i\)'s local frame instead of the global world frame?""",
            answer = """In world-frame integration, changing Keyframe \(i\)'s orientation \(R_i\) or velocity \(\mathbf{v}_i\) during nonlinear bundle adjustment changes the rotated accelerations \(R(t)\mathbf{f}(t)\) at every millisecond, forcing a costly re-integration of hundreds of raw IMU samples on every LM iteration. Preintegrating in Keyframe \(i\)'s local frame makes \((\Delta\tilde{R}_{ij}, \Delta\tilde{\mathbf{v}}_{ij}, \Delta\tilde{\mathbf{p}}_{ij})\) completely independent of \((R_i, \mathbf{v}_i, \mathbf{p}_i)\), and first-order bias Jacobians update biases in \(O(1)\) time."""
        ),
        SelfCheckQuestion(
            question = """Why does a camera-IMU robot moving at strictly constant velocity along a straight rail fail to recover monocular metric scale \(s\), even with a perfect noise-free IMU and camera?""",
            answer = """At constant velocity (\(\mathbf{a}_W = \mathbf{0}\)), the accelerometer measures only pure rotated gravity \(-R^\top \mathbf{g}_W\) and carries zero information about how fast the robot is translating. Scaling the unknown metric scale \(s\) and every velocity \(\mathbf{v}_k\) by the same constant \(\alpha\) leaves every single visual-inertial constraint identically satisfied, creating a strict nullspace in the linear alignment matrix \(A\)."""
        ),
        SelfCheckQuestion(
            question = """Why does Huber IRLS PnP on \(SE(3)\) resist 25% gross pixel outliers so much better than standard \(L_2\) Gauss–Newton?""",
            answer = """In \(L_2\) least squares, an outlier with residual \(e = 60\text{ px}\) contributes a gradient pull proportional to \(60\) (and squared cost \(3600\)), overpowering dozens of \(0.3\text{ px}\) inliers. Under a Huber kernel with \(\delta = 2.5\text{ px}\), its IRLS weight drops to \(w = \delta / e \approx 0.04\), capping its gradient pull to a constant \(\delta = 2.5\) so the consensus of inliers dominates the \(SE(3)\) update."""
        )
    )
)
