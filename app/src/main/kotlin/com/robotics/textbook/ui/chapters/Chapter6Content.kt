package com.robotics.textbook.ui.chapters

import com.robotics.textbook.ui.components.CalloutKind
import com.robotics.textbook.ui.components.DerivationStep
import com.robotics.textbook.ui.components.NotationItem
import com.robotics.textbook.ui.components.SelfCheckQuestion
import com.robotics.textbook.ui.components.TextbookBlock
import com.robotics.textbook.ui.components.TextbookChapter

private val PINHOLE_SVG = """
<svg viewBox="0 0 360 178" xmlns="http://www.w3.org/2000/svg">
  <rect x="0" y="0" width="360" height="178" fill="#0B101B" rx="8"/>
  <!-- Optical axis +Z_C -->
  <line x1="28" y1="95" x2="335" y2="95" stroke="#38BDF8" stroke-width="1.4" stroke-dasharray="5,4"/>
  <text x="322" y="88" fill="#38BDF8" font-size="11" font-family="monospace">+Z_C</text>
  <!-- Camera center O_C and downward +Y_C axis -->
  <circle cx="52" cy="95" r="4.5" fill="#F8FAFC"/>
  <text x="30" y="89" fill="#F8FAFC" font-size="10.5" font-family="monospace">O_C</text>
  <line x1="52" y1="99" x2="52" y2="124" stroke="#10B981" stroke-width="1.6"/>
  <polygon points="52,126 48.5,120 55.5,120" fill="#10B981"/>
  <text x="20" y="124" fill="#10B981" font-size="9.5" font-family="monospace">+Y_C</text>
  <!-- Virtual image plane at z = f -->
  <line x1="145" y1="30" x2="145" y2="155" stroke="#22D3EE" stroke-width="2.2"/>
  <text x="145" y="21" text-anchor="middle" fill="#22D3EE" font-size="10" font-family="sans-serif">Image plane (z = f)</text>
  <!-- Focal length brace -->
  <line x1="52" y1="148" x2="145" y2="148" stroke="#94A3B8" stroke-width="1.2"/>
  <line x1="52" y1="143" x2="52" y2="153" stroke="#94A3B8" stroke-width="1.2"/>
  <line x1="145" y1="143" x2="145" y2="153" stroke="#94A3B8" stroke-width="1.2"/>
  <text x="98" y="164" text-anchor="middle" fill="#94A3B8" font-size="11" font-family="monospace">f</text>
  <!-- 3D world point P_C = (X, Y, Z) -->
  <circle cx="290" cy="38" r="4.8" fill="#FBBF24"/>
  <text x="290" y="26" text-anchor="middle" fill="#FBBF24" font-size="10.5" font-family="monospace">P_C (X,Y,Z)</text>
  <!-- Depth drop line -->
  <line x1="290" y1="38" x2="290" y2="95" stroke="#FBBF24" stroke-width="1.2" stroke-dasharray="3,3"/>
  <text x="296" y="70" fill="#FBBF24" font-size="10" font-family="monospace">−Y_C</text>
  <!-- Projection ray from P_C to O_C -->
  <line x1="52" y1="95" x2="290" y2="38" stroke="#F43F5E" stroke-width="1.8"/>
  <!-- Projected point on image plane: x=145, y=95 - (57 * 93 / 238) = 72.7 -->
  <circle cx="145" cy="72.7" r="4.2" fill="#F43F5E"/>
  <line x1="141" y1="69" x2="124" y2="56" stroke="#F43F5E" stroke-width="1" stroke-dasharray="2,2"/>
  <text x="12" y="52" fill="#F43F5E" font-size="9.5" font-family="monospace">p = (f X/Z, f Y/Z)</text>
  <!-- Principal point c -->
  <circle cx="145" cy="95" r="3" fill="#38BDF8"/>
  <text x="151" y="109" fill="#38BDF8" font-size="10" font-family="monospace">(c_x, c_y)</text>
  <!-- Depth Z label -->
  <line x1="52" y1="132" x2="290" y2="132" stroke="#64748B" stroke-width="1"/>
  <text x="195" y="128" fill="#94A3B8" font-size="10.5" font-family="monospace">Depth Z</text>
</svg>
""".trimIndent()

private val DISTORTION_SVG = """
<svg viewBox="0 0 360 130" xmlns="http://www.w3.org/2000/svg">
  <rect x="0" y="0" width="360" height="130" fill="#0B101B" rx="8"/>
  <!-- Ideal Grid -->
  <g transform="translate(22,20)">
    <rect x="0" y="0" width="84" height="72" fill="none" stroke="#38BDF8" stroke-width="1.6"/>
    <line x1="28" y1="0" x2="28" y2="72" stroke="#38BDF8" stroke-width="1"/>
    <line x1="56" y1="0" x2="56" y2="72" stroke="#38BDF8" stroke-width="1"/>
    <line x1="0" y1="24" x2="84" y2="24" stroke="#38BDF8" stroke-width="1"/>
    <line x1="0" y1="48" x2="84" y2="48" stroke="#38BDF8" stroke-width="1"/>
    <text x="42" y="92" text-anchor="middle" fill="#38BDF8" font-size="9.5" font-family="monospace">Ideal (k₁=0)</text>
  </g>
  <!-- Barrel Distortion (k1 < 0) -->
  <g transform="translate(138,20)">
    <path d="M 8,8 Q 42,-3 76,8 Q 87,36 76,64 Q 42,75 8,64 Q -3,36 8,8 Z" fill="none" stroke="#FBBF24" stroke-width="1.8"/>
    <path d="M 30,4 Q 25,36 30,68" fill="none" stroke="#FBBF24" stroke-width="1.1"/>
    <path d="M 54,4 Q 59,36 54,68" fill="none" stroke="#FBBF24" stroke-width="1.1"/>
    <path d="M 4,26 Q 42,20 80,26" fill="none" stroke="#FBBF24" stroke-width="1.1"/>
    <path d="M 4,46 Q 42,52 80,46" fill="none" stroke="#FBBF24" stroke-width="1.1"/>
    <text x="42" y="92" text-anchor="middle" fill="#FBBF24" font-size="9.5" font-family="monospace">Barrel (k₁&lt;0)</text>
  </g>
  <!-- Pincushion Distortion (k1 > 0) -->
  <g transform="translate(254,20)">
    <path d="M 0,0 Q 42,13 84,0 Q 72,36 84,72 Q 42,59 0,72 Q 12,36 0,0 Z" fill="none" stroke="#C084FC" stroke-width="1.8"/>
    <path d="M 28,6 Q 34,36 28,66" fill="none" stroke="#C084FC" stroke-width="1.1"/>
    <path d="M 56,6 Q 50,36 56,66" fill="none" stroke="#C084FC" stroke-width="1.1"/>
    <path d="M 6,24 Q 42,31 78,24" fill="none" stroke="#C084FC" stroke-width="1.1"/>
    <path d="M 6,48 Q 42,41 78,48" fill="none" stroke="#C084FC" stroke-width="1.1"/>
    <text x="42" y="92" text-anchor="middle" fill="#C084FC" font-size="9.5" font-family="monospace">Pincushion (k₁&gt;0)</text>
  </g>
</svg>
""".trimIndent()

val CHAPTER_6_TEXTBOOK = TextbookChapter(
    number = 6,
    title = "Pinhole Camera, SE(3) & Lens Distortion",
    subtitle = "Welcome to Track 2! Extending Lie theory from pure rotations SO(3) to full 6-DOF rigid poses SE(3), deriving the projective pinhole camera model K[R|t], modeling Brown–Conrady lens distortion, and controlling your real Camera2 optics.",
    prerequisites = """Track 1 (Chapters 1–2: \(SO(3)\), \(\mathrm{Exp}/\mathrm{Log}\), left Jacobian \(J_l\)) plus basic 3D geometry and similar triangles.""",
    notation = listOf(
        NotationItem("""SE(3),\; \mathfrak{se}(3)""", "Special Euclidean group of 6-DOF rigid poses \\(T = \\begin{bmatrix}R & \\mathbf{t} \\\\ \\mathbf{0}^\\top & 1\\end{bmatrix}\\) and its twist Lie algebra."),
        NotationItem("""\boldsymbol{\xi} = [\boldsymbol{\rho};\; \boldsymbol{\phi}] \in \mathbb{R}^6""", "6-DOF twist coordinates mapping to \\(SE(3)\\) via \\(\\mathrm{Exp}(\\boldsymbol{\\xi}) = \\exp([\\boldsymbol{\\xi}]_\\wedge)\\)."),
        NotationItem("""\{C\}""", "Computer-vision **Camera frame**: \\(+X_C\\) right, \\(+Y_C\\) down in the image, \\(+Z_C\\) forward along the optical axis."),
        NotationItem("""\mathbb{P}^2,\; \tilde{\mathbf{u}} \sim [u, v, 1]^\top""", "2D projective plane: homogeneous coordinates defined up to non-zero scale \\(\\lambda \\neq 0\\)."),
        NotationItem("""K \in \mathbb{R}^{3\times 3}""", "Camera **intrinsic matrix** containing focal lengths \\((f_x, f_y)\\) and principal point \\((c_x, c_y)\\) in pixels."),
        NotationItem("""(k_1, k_2, k_3, p_1, p_2)""", "Brown–Conrady **radial** and **tangential** lens distortion coefficients.")
    ),
    blocks = listOf(
        // 6.1
        TextbookBlock.Heading("6.1", "From SO(3) to SE(3): 6-DOF Rigid Poses & Twist Coordinates"),
        TextbookBlock.Prose(
            """Throughout Track 1, our IMU lived at the origin and only cared about 3D orientation \(R \in SO(3)\). The moment we add a camera, **translation matters**: moving a camera \(10\text{ cm}\) sideways creates parallax, changes perspective, and lets us triangulate 3D geometry!

Combining rotation \(R \in SO(3)\) and translation \(\mathbf{t} \in \mathbb{R}^3\) into a single \(4\times 4\) homogeneous matrix gives the **Special Euclidean Group \(SE(3)\)**:"""
        ),
        TextbookBlock.Equation(
            latex = """T_{CW} = \begin{bmatrix} R_{CW} & \mathbf{t}_{CW} \\ \mathbf{0}^\top & 1 \end{bmatrix} \in SE(3), \qquad T_{CW}^{-1} = T_{WC} = \begin{bmatrix} R_{CW}^\top & -R_{CW}^\top \mathbf{t}_{CW} \\ \mathbf{0}^\top & 1 \end{bmatrix}""",
            caption = """Extrinsic pose \(T_{CW}\) transforms a 3D world point into the camera frame: \(\mathbf{P}_C = R_{CW}\mathbf{P}_W + \mathbf{t}_{CW}\). Notice the camera's own optical center in world coordinates is \(\mathbf{O}_W = -R_{CW}^\top \mathbf{t}_{CW}\)!"""
        ),
        TextbookBlock.Prose(
            """Just like \(SO(3)\), \(SE(3)\) is a curved **Lie group** whose tangent space at the identity is the 6D Lie algebra \(\mathfrak{se}(3)\) (following Solà et al. 2018 and Barfoot 2017). Stacking a translational twist \(\boldsymbol{\rho} \in \mathbb{R}^3\) and rotation vector \(\boldsymbol{\phi} \in \mathbb{R}^3\) into \(\boldsymbol{\xi} = [\boldsymbol{\rho};\; \boldsymbol{\phi}] \in \mathbb{R}^6\):"""
        ),
        TextbookBlock.Equation(
            latex = """[\boldsymbol{\xi}]_\wedge \triangleq \begin{bmatrix} [\boldsymbol{\phi}]_\times & \boldsymbol{\rho} \\ \mathbf{0}^\top & 0 \end{bmatrix} \in \mathfrak{se}(3) \implies \mathrm{Exp}(\boldsymbol{\xi}) = \exp([\boldsymbol{\xi}]_\wedge) = \begin{bmatrix} \mathrm{Exp}(\boldsymbol{\phi}) & J_l(\boldsymbol{\phi})\,\boldsymbol{\rho} \\ \mathbf{0}^\top & 1 \end{bmatrix}""",
            caption = """Exact exponential map on \(SE(3)\)! Notice that the translation block is \(J_l(\boldsymbol{\phi})\boldsymbol{\rho}\)—NOT simply \(\boldsymbol{\rho}\)—because rotating while translating traces a circular screw arc."""
        ),
        TextbookBlock.Derivation(
            title = """Deriving \(\mathrm{Exp}(\boldsymbol{\xi}) = \exp([\boldsymbol{\xi}]_\wedge)\) on \(SE(3)\) and Why the Left Jacobian \(J_l(\boldsymbol{\phi})\) Appears""",
            steps = listOf(
                DerivationStep(
                    prose = """Compute successive powers of the block-upper-triangular \(4\times 4\) matrix \([\boldsymbol{\xi}]_\wedge = \begin{bmatrix} [\boldsymbol{\phi}]_\times & \boldsymbol{\rho} \\ \mathbf{0}^\top & 0 \end{bmatrix}\):""",
                    equationLatex = """[\boldsymbol{\xi}]_\wedge^k = \begin{bmatrix} [\boldsymbol{\phi}]_\times^k & [\boldsymbol{\phi}]_\times^{k-1}\boldsymbol{\rho} \\ \mathbf{0}^\top & 0 \end{bmatrix} \quad (k \ge 1)"""
                ),
                DerivationStep(
                    prose = """Plug directly into the matrix exponential power series \(\exp([\boldsymbol{\xi}]_\wedge) = I_4 + \sum_{k=1}^\infty \frac{1}{k!}[\boldsymbol{\xi}]_\wedge^k\):""",
                    equationLatex = """\exp([\boldsymbol{\xi}]_\wedge) = \begin{bmatrix} \sum_{k=0}^\infty \frac{1}{k!}[\boldsymbol{\phi}]_\times^k & \left(\sum_{k=0}^\infty \frac{1}{(k+1)!}[\boldsymbol{\phi}]_\times^k\right)\boldsymbol{\rho} \\ \mathbf{0}^\top & 1 \end{bmatrix}"""
                ),
                DerivationStep(
                    prose = """The top-left sum is Rodrigues' formula \(\mathrm{Exp}(\boldsymbol{\phi}) = \exp([\boldsymbol{\phi}]_\times)\) from Chapter 2, and the top-right coefficient series \(\sum_{k=0}^\infty \frac{1}{(k+1)!}[\boldsymbol{\phi}]_\times^k\) is literally the **left Jacobian of \(SO(3)\)** \(J_l(\boldsymbol{\phi}) = J_r(-\boldsymbol{\phi})\)! Inverting the map for the vectorized logarithm \(\mathrm{Log}(T) = [\boldsymbol{\rho};\,\boldsymbol{\phi}] \in \mathbb{R}^6\) simply recovers \(\boldsymbol{\phi} = \mathrm{Log}(R)\) and \(\boldsymbol{\rho} = J_l^{-1}(\boldsymbol{\phi})\,\mathbf{t}\)."""
                )
            )
        ),

        // 6.2
        TextbookBlock.Heading("6.2", "Homogeneous Coordinates & the Pinhole Camera Model"),
        TextbookBlock.Prose(
            """An ideal pinhole camera maps every 3D point \(\mathbf{P}_C = [X, Y, Z]^\top\) in front of the camera (\(Z > 0\)) to the intersection of the light ray through the optical center \(O_C\) with the virtual image plane at \(z = f\):"""
        ),
        TextbookBlock.Diagram(
            svg = PINHOLE_SVG,
            caption = """Virtual front-facing pinhole geometry: placing the image plane at \(z = +f\) avoids the upside-down image flip while preserving identical similar-triangle math."""
        ),
        TextbookBlock.Prose(
            """By similar triangles, the projected point on the **normalized image plane** (\(z = 1\)) is \((x_n, y_n) = (X/Z,\; Y/Z)\). Scaling by the pixel focal lengths \((f_x, f_y)\) and shifting to the pixel origin at the top-left corner via the **principal point** \((c_x, c_y)\) produces pixel coordinates \((u, v)\).

Because division by \(Z\) is nonlinear in Euclidean coordinates, projective geometry lifts 2D pixels into the **projective plane \(\mathbb{P}^2\)** using homogeneous coordinates \(\tilde{\mathbf{u}} = [u, v, 1]^\top\), where any non-zero scalar multiple \(\lambda \tilde{\mathbf{u}}\) represents the exact same pixel! That turns perspective projection into a **single linear \(3\times 4\) matrix product**:"""
        ),
        TextbookBlock.Equation(
            latex = """\lambda \begin{bmatrix} u \\ v \\ 1 \end{bmatrix} = \underbrace{\begin{bmatrix} f_x & 0 & c_x \\ 0 & f_y & c_y \\ 0 & 0 & 1 \end{bmatrix}}_{K} \underbrace{\begin{bmatrix} R_{CW} & \mathbf{t}_{CW} \end{bmatrix}}_{[R\mid\mathbf{t}]} \begin{bmatrix} X_W \\ Y_W \\ Z_W \\ 1 \end{bmatrix}, \qquad \lambda = Z_C""",
            caption = """The fundamental pinhole projection equation. Dividing by the third entry \(\lambda = Z_C\) recovers pixel coordinates \((u, v)\)."""
        ),
        TextbookBlock.Derivation(
            title = "Connecting Physical Millimeters to Pixel Intrinsics K & Back-Projection Rays",
            steps = listOf(
                DerivationStep(
                    prose = """If a camera lens has physical focal length \(f_{\text{mm}}\) and a CMOS sensor of physical width \(W_{\text{mm}}\) spanning \(W_{\text{px}}\) pixels, the pixel pitch is \(s_x = W_{\text{mm}} / W_{\text{px}}\) and the pixel focal length is:""",
                    equationLatex = """f_x = \frac{f_{\text{mm}}}{s_x} = f_{\text{mm}}\,\frac{W_{\text{px}}}{W_{\text{mm}}}, \qquad \mathrm{HFOV} = 2\arctan\!\left(\frac{W_{\text{px}}}{2 f_x}\right)"""
                ),
                DerivationStep(
                    prose = """Given a pixel \(\tilde{\mathbf{u}} = [u, v, 1]^\top\), we cannot recover the 3D point's depth \(Z_C\) from a single image (every point along the ray \(\lambda \mathbf{d}_C\) projects to the exact same pixel—**monocular scale ambiguity**!). However, multiplying by \(K^{-1}\) recovers the exact **3D bearing ray** in camera coordinates:""",
                    equationLatex = """\mathbf{d}_C = K^{-1}\tilde{\mathbf{u}} = \begin{bmatrix} (u - c_x)/f_x \\ (v - c_y)/f_y \\ 1 \end{bmatrix}, \qquad \hat{\mathbf{d}}_C = \frac{\mathbf{d}_C}{\|\mathbf{d}_C\|} \in S^2"""
                )
            )
        ),

        // 6.3
        TextbookBlock.Heading("6.3", "Lens Distortion: Brown–Conrady Radial & Tangential Model"),
        TextbookBlock.Prose(
            """A tiny pinhole lets in almost no light, so real cameras use multi-element glass lenses. Wide-angle smartphone lenses bend light more strongly near the edges than at the optical center—causing **straight 3D lines to curve** in the image!"""
        ),
        TextbookBlock.Diagram(
            svg = DISTORTION_SVG,
            caption = """Radial distortion warps straight lines outward (barrel, \(k_1 < 0\), common on wide phone lenses) or inward (pincushion, \(k_1 > 0\))."""
        ),
        TextbookBlock.Prose(
            """Crucially, lens distortion acts on the **normalized image plane** \((x_n, y_n) = (X/Z, Y/Z)\) *before* multiplying by \(K\). The standard **Brown–Conrady model** (Conrady 1919; Brown 1966) adds radial distortion \((k_1, k_2, k_3)\) plus tangential decentering distortion \((p_1, p_2)\) (when lens elements aren't perfectly parallel to the CMOS sensor):"""
        ),
        TextbookBlock.Equation(
            latex = """\begin{aligned} x_d &= x_n\!\left(1 + k_1 r^2 + k_2 r^4 + k_3 r^6\right) + 2p_1 x_n y_n + p_2(r^2 + 2x_n^2) \\ y_d &= y_n\!\left(1 + k_1 r^2 + k_2 r^4 + k_3 r^6\right) + p_1(r^2 + 2y_n^2) + 2p_2 x_n y_n \end{aligned}, \qquad r^2 = x_n^2 + y_n^2""",
            caption = """Brown–Conrady forward distortion map, followed by \(u = f_x x_d + c_x,\; v = f_y y_d + c_y\)."""
        ),
        TextbookBlock.Derivation(
            title = "Inverting Distortion (Undistortion) via 2D Newton–Raphson",
            steps = listOf(
                DerivationStep(
                    prose = """When unprojecting a detected pixel \((u, v)\) back into a 3D ray, we first apply \(K^{-1}\) to obtain \((x_d, y_d)\), and must solve the nonlinear system \(\mathbf{g}(x_n, y_n) = (x_d, y_d)\) for the ideal coordinates \((x_n, y_n)\). Unlike forward projection, there is **no simple closed-form inverse**."""
                ),
                DerivationStep(
                    prose = """Starting from \((x_0, y_0) = (x_d, y_d)\), we compute the exact \(2\times 2\) Jacobian \(J = \frac{\partial(x_d, y_d)}{\partial(x_n, y_n)}\) and iterate Newton–Raphson:""",
                    equationLatex = """\begin{bmatrix} x_{k+1} \\ y_{k+1} \end{bmatrix} = \begin{bmatrix} x_k \\ y_k \end{bmatrix} - J(x_k, y_k)^{-1} \left(\mathbf{g}(x_k, y_k) - \begin{bmatrix} x_d \\ y_d \end{bmatrix}\right)"""
                ),
                DerivationStep(
                    prose = """With quadratic convergence, `DistortionCoeffs.undistortNormalized` in `:core-math` hits machine precision (\(< 10^{-11}\)) in just 4–5 iterations even under heavy wide-angle distortion \(k_1 = -0.35\)."""
                )
            )
        ),
        TextbookBlock.LabCheckpoint(
            title = "Bend Straight Lines & Morph a 3D Camera Frustum Live",
            prompt = """Open the **Pinhole & Lens** sandbox!
• In **2D Distortion Grid** mode, slide **\(k_1\)** negative (barrel) and positive (pincushion) to watch straight lines bow and red pixel-error vectors grow quadratically with radius \(r^2\). Slide **\(\Delta c_x\)** to see what happens when OIS shifts the principal point!
• Switch to **3D SE(3) Frustum** mode and drag the **Focal Length \(f\)** slider from \(14\text{ mm}\) to \(85\text{ mm}\) to watch the 3D camera frustum pyramid physically narrow while orbiting in OpenGL!""",
            buttonLabel = "Launch Pinhole & Lens Sandbox",
            targetLabKey = "pinhole_sandbox"
        ),

        // 6.4
        TextbookBlock.Heading("6.4", "Smartphone Camera Hardware Pitfalls for Robotics"),
        TextbookBlock.Prose(
            """Consumer phone cameras are engineered for pretty photos, not metric geometry—which creates three famous traps every Visual-Inertial SLAM engineer must tame via Android's **Camera2 API**:
• **Focus Breathing:** Autofocus physically slides the lens barrel closer or farther from the CMOS chip. Changing focus distance changes the effective focal length \(f_x, f_y\) by several percent! For calibration and VO, we lock `CONTROL_AF_MODE_OFF` and fix `LENS_FOCUS_DISTANCE`.
• **Optical Image Stabilization (OIS):** OIS floats the lens on voice-coil actuators to counter hand shake—which **moves the principal point \((c_x, c_y)\) dynamically** and violates rigid Camera–IMU extrinsics! In robotics mode we disable `LENS_OPTICAL_STABILIZATION_MODE_OFF`.
• **Rolling Shutter & Timestamp Sync:** Phone CMOS sensors expose row-by-row top-to-bottom (~10–20 ms skew), and Camera2 frames must report `SENSOR_INFO_TIMESTAMP_SOURCE_REALTIME` (`CLOCK_BOOTTIME`) to share the exact same hardware clock as our IMU from Track 1!"""
        ),
        TextbookBlock.Callout(
            kind = CalloutKind.HARDWARE,
            title = "Inspecting Your Android Smartphone's Real Optics",
            body = """In the **Live Camera2** lab, we read your phone's real CMOS dimensions, focal length, factory calibration \(K\), and `CLOCK_BOOTTIME` status—and let you tap **anywhere** on the live camera feed to compute the exact 3D unit bearing ray \(\hat{\mathbf{d}}_C = K^{-1}\tilde{\mathbf{u}}/\|\cdot\|\) in real time!"""
        ),
        TextbookBlock.LabCheckpoint(
            title = "Unlock Manual Focus, OIS & Live 3D Ray Unprojection",
            prompt = """Open the **Live Camera2** lab and grant camera permission.
• **Tap any object** in your room to inspect its exact pixel \((u, v)\), normalized coordinates \((x_n, y_n)\), unit 3D ray \(\hat{\mathbf{d}}_C\), and off-axis angle \(\alpha\).
• Enable **Manual Focus Lock** and slowly rack the focus slider from \(\infty\) (\(0\text{ D}\)) to macro—watch the field of view subtly zoom in/out (**focus breathing**)!""",
            buttonLabel = "Launch Live Camera2 Lab",
            targetLabKey = "camera2_live"
        )
    ),
    selfChecks = listOf(
        SelfCheckQuestion(
            question = """Why can't we recover the true distance (depth \(Z_C\)) of a single 3D point from a single calibrated pinhole image, even when \(K\) and \(D\) are known exactly?""",
            answer = """In the pinhole equation \(\lambda\tilde{\mathbf{u}} = K\mathbf{P}_C\), multiplying \(\mathbf{P}_C\) by any positive scalar \(s > 0\) scales \(\lambda \to s\lambda\) while leaving pixel coordinates \((u, v) = (f_x X/Z + c_x,\; f_y Y/Z + c_y)\) **completely invariant**. Every point along the ray \(\{s\,\hat{\mathbf{d}}_C \mid s > 0\}\) maps to the exact same pixel! Recovering depth requires either two separated views (Chapter 9 triangulation), a known object size (Chapter 7/8), or fusing metric IMU acceleration (Chapter 10)."""
        ),
        SelfCheckQuestion(
            question = """If a camera's world-to-camera pose is \(T_{CW} = [R_{CW} \mid \mathbf{t}_{CW}]\), why is the camera's position in world coordinates equal to \(-R_{CW}^\top \mathbf{t}_{CW}\) rather than \(+\mathbf{t}_{CW}\)?""",
            answer = """The vector \(\mathbf{t}_{CW}\) is the position of the **world origin** expressed in the **camera frame** (plug \(\mathbf{P}_W = \mathbf{0}\) into \(\mathbf{P}_C = R_{CW}\mathbf{P}_W + \mathbf{t}_{CW}\)). To find the camera center \(\mathbf{O}_W\) (where \(\mathbf{P}_C = \mathbf{0}\)), solve \(R_{CW}\mathbf{O}_W + \mathbf{t}_{CW} = \mathbf{0} \implies \mathbf{O}_W = -R_{CW}^\top \mathbf{t}_{CW}\), which is the translation block of \(T_{WC} = T_{CW}^{-1}\)."""
        ),
        SelfCheckQuestion(
            question = """Why must lens distortion be applied to normalized coordinates \((x_n, y_n)\) *before* multiplying by \(K\), instead of directly to raw pixel coordinates \((u, v)\)?""",
            answer = """Optical distortion is radially symmetric around the **optical axis** \((x_n, y_n) = (0, 0)\), not around the top-left pixel corner \((0, 0)\), and depends on the dimensionless tangent of the ray angle \(r = \tan\alpha = \sqrt{x_n^2 + y_n^2}\)—making \((k_1, k_2, p_1, p_2)\) resolution-independent across preview sizes and sensor crops!"""
        )
    )
)
