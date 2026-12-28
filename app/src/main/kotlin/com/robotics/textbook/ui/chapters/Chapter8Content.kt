package com.robotics.textbook.ui.chapters

import com.robotics.textbook.ui.components.CalloutKind
import com.robotics.textbook.ui.components.DerivationStep
import com.robotics.textbook.ui.components.NotationItem
import com.robotics.textbook.ui.components.SelfCheckQuestion
import com.robotics.textbook.ui.components.TextbookBlock
import com.robotics.textbook.ui.components.TextbookChapter

private val ZHANG_IAC_SVG = """
<svg viewBox="0 0 360 186" xmlns="http://www.w3.org/2000/svg">
  <rect x="0" y="0" width="360" height="186" fill="#0B101B" rx="8"/>
  <!-- Camera optical center & image plane -->
  <circle cx="52" cy="88" r="4.5" fill="#F8FAFC"/>
  <text x="20" y="106" fill="#F8FAFC" font-size="9.5" font-family="monospace">Camera O</text>
  <line x1="92" y1="36" x2="92" y2="140" stroke="#38BDF8" stroke-width="2.2"/>
  <ellipse cx="92" cy="88" rx="9" ry="30" fill="rgba(56,189,248,0.16)" stroke="#38BDF8" stroke-width="1.4" stroke-dasharray="3,2"/>
  <text x="64" y="27" fill="#38BDF8" font-size="10" font-family="monospace">IAC ω = K⁻ᵀK⁻¹</text>

  <!-- Rays from O through image plane to 3 tilted boards -->
  <line x1="52" y1="88" x2="215" y2="30" stroke="#64748B" stroke-width="1" stroke-dasharray="3,3"/>
  <line x1="52" y1="88" x2="265" y2="90" stroke="#64748B" stroke-width="1" stroke-dasharray="3,3"/>
  <line x1="52" y1="88" x2="225" y2="144" stroke="#64748B" stroke-width="1" stroke-dasharray="3,3"/>

  <!-- Board 1 -->
  <polygon points="188,18 258,28 242,60 172,48" fill="rgba(251,191,36,0.14)" stroke="#FBBF24" stroke-width="1.8"/>
  <text x="264" y="40" fill="#FBBF24" font-size="10" font-family="monospace">View 1 (H₁)</text>
  <text x="264" y="53" fill="#94A3B8" font-size="9" font-family="monospace">2 eqs on ω</text>

  <!-- Board 2 -->
  <polygon points="212,68 272,76 266,112 206,102" fill="rgba(16,185,129,0.14)" stroke="#10B981" stroke-width="1.8"/>
  <text x="278" y="88" fill="#10B981" font-size="10" font-family="monospace">View 2 (H₂)</text>
  <text x="278" y="101" fill="#94A3B8" font-size="9" font-family="monospace">+2 eqs on ω</text>

  <!-- Board 3 (bottom vertex at y=156, leaving 22 px clearance above footer) -->
  <polygon points="182,122 254,114 266,148 194,156" fill="rgba(244,63,94,0.14)" stroke="#F43F5E" stroke-width="1.8"/>
  <text x="272" y="134" fill="#F43F5E" font-size="10" font-family="monospace">View 3 (H₃)</text>
  <text x="272" y="147" fill="#94A3B8" font-size="9" font-family="monospace">+2 eqs → 6≥5</text>

  <text x="180" y="177" text-anchor="middle" fill="#CBD5E1" font-size="9" font-family="monospace">h₁ᵀωh₂ = 0  &amp;  h₁ᵀωh₁ = h₂ᵀωh₂  (distinct tilts!)</text>
</svg>
""".trimIndent()

private val SCHUR_HESSIAN_SVG = """
<svg viewBox="0 0 360 155" xmlns="http://www.w3.org/2000/svg">
  <rect x="0" y="0" width="360" height="155" fill="#0B101B" rx="8"/>
  <!-- Left: Full Block-Arrow Hessian -->
  <g transform="translate(18,22)">
    <rect x="0" y="0" width="112" height="112" fill="#0F172A" stroke="#334155" stroke-width="1.2"/>
    <rect x="2" y="2" width="28" height="28" fill="rgba(56,189,248,0.45)" stroke="#38BDF8" stroke-width="1.3"/>
    <text x="11" y="20" fill="#F8FAFC" font-size="11" font-family="monospace">U</text>
    <rect x="32" y="2" width="78" height="28" fill="rgba(251,191,36,0.28)" stroke="#FBBF24" stroke-width="1.1"/>
    <text x="64" y="20" fill="#FBBF24" font-size="10.5" font-family="monospace">W</text>
    <rect x="2" y="32" width="28" height="78" fill="rgba(251,191,36,0.28)" stroke="#FBBF24" stroke-width="1.1"/>
    <text x="8" y="74" fill="#FBBF24" font-size="10.5" font-family="monospace">Wᵀ</text>
    <rect x="34" y="34" width="22" height="22" fill="rgba(16,185,129,0.40)" stroke="#10B981" stroke-width="1.2"/>
    <text x="38" y="49" fill="#F8FAFC" font-size="9.5" font-family="monospace">V₁</text>
    <rect x="60" y="60" width="22" height="22" fill="rgba(16,185,129,0.40)" stroke="#10B981" stroke-width="1.2"/>
    <text x="64" y="75" fill="#F8FAFC" font-size="9.5" font-family="monospace">V₂</text>
    <rect x="86" y="86" width="22" height="22" fill="rgba(16,185,129,0.40)" stroke="#10B981" stroke-width="1.2"/>
    <text x="90" y="101" fill="#F8FAFC" font-size="9.5" font-family="monospace">V₃</text>
    <text x="4" y="126" fill="#94A3B8" font-size="9.5" font-family="monospace">(6+6M)×(6+6M) Hessian</text>
  </g>

  <line x1="142" y1="78" x2="196" y2="78" stroke="#38BDF8" stroke-width="2"/>
  <polygon points="196,78 188,73 188,83" fill="#38BDF8"/>
  <text x="144" y="68" fill="#38BDF8" font-size="10" font-family="monospace">Schur</text>
  <text x="142" y="94" fill="#94A3B8" font-size="9" font-family="monospace">O(M) cost</text>

  <!-- Right: Reduced 6x6 Intrinsics System -->
  <g transform="translate(212,42)">
    <rect x="0" y="0" width="54" height="54" fill="rgba(56,189,248,0.28)" stroke="#38BDF8" stroke-width="1.8"/>
    <text x="18" y="31" fill="#F8FAFC" font-size="13" font-family="monospace">S</text>
    <text x="60" y="31" fill="#F8FAFC" font-size="12" font-family="monospace">δk = g̃</text>
    <text x="-4" y="74" fill="#38BDF8" font-size="9.5" font-family="monospace">S = U − Σ WᵢVᵢ⁻¹Wᵢᵀ</text>
    <text x="-4" y="89" fill="#10B981" font-size="9.5" font-family="monospace">Only 6×6 dense solve!</text>
  </g>
</svg>
""".trimIndent()

val CHAPTER_8_TEXTBOOK = TextbookChapter(
    number = 8,
    title = "Camera Calibration (Zhang's Method & Self-Calibration)",
    subtitle = """How to recover a camera's metric intrinsics \(K\) and nonlinear lens distortion \((k_1, k_2)\) from multiple planar views via the Image of the Absolute Conic \(\omega = K^{-\top}K^{-1}\)—plus Schur-complement Levenberg–Marquardt on \(SO(3)\times\mathbb{R}^3\) and targetless pure-rotation self-calibration.""",
    prerequisites = """Chapter 6 (pinhole \(K\), Brown–Conrady distortion, \(SE(3)\)), Chapter 7 (planar homographies \(H\), Hartley DLT), and \(SO(3)\) exponential maps from Chapter 2.""",
    notation = listOf(
        NotationItem("""\omega = K^{-\top}K^{-1}""", """**Image of the Absolute Conic (IAC)**: symmetric positive-definite \(3\times 3\) conic encoding all metric ray angles in pixel space."""),
        NotationItem("""\omega^* = \omega^{-1} = K K^\top""", """**Dual Image of the Absolute Conic (DIAC)**—key invariant under pure camera rotations \(H_\infty = K R K^{-1}\)."""),
        NotationItem("""\mathbf{b} \in \mathbb{R}^6""", """Vectorized upper triangle \([B_{11}, B_{12}, B_{22}, B_{13}, B_{23}, B_{33}]^\top\) of \(\omega\) (5-vector when skew \(\gamma = 0\))."""),
        NotationItem("""V_{\text{IAC}} \in \mathbb{R}^{2M\times 6}""", """Stacked linear IAC constraint matrix from \(M\) planar homographies \(H_1, \dots, H_M\) (distinct from the Schur pose Hessian blocks \(V_i\))."""),
        NotationItem("""\delta\boldsymbol{\phi}_i \in \mathbb{R}^3""", """Left-tangent \(\mathfrak{so}(3)\) rotation update \(R_i \leftarrow \mathrm{Exp}(\delta\boldsymbol{\phi}_i)\,R_i = \exp([\delta\boldsymbol{\phi}_i]_\times) R_i\) paired with \(\mathbf{t}_i \leftarrow \mathbf{t}_i + \delta\mathbf{t}_i\) on \(SO(3)\times\mathbb{R}^3\)."""),
        NotationItem("""S = U - \sum_i W_i V_i^{-1} W_i^\top""", """**Schur complement** eliminating the \(6M\) pose variables (\(V_i\) = per-view \(6\times 6\) pose Hessian) to yield a tiny \(6\times 6\) intrinsics update.""")
    ),
    blocks = listOf(
        // 8.1
        TextbookBlock.Heading("8.1", "Why Calibrate? Upgrading Projective to Metric Geometry"),
        TextbookBlock.Prose(
            """In Chapter 7, you saw that a planar homography \(H \in \mathrm{PGL}(3)\) maps any flat surface into an image without knowing anything about the camera. Yet the moment we wanted to extract a 3D pose \(T_{CW} \in SE(3)\) or drop a 3D AR cube onto a book, we needed \(K^{-1} H\). Without the intrinsic matrix \(K\), a camera is merely a projective sensor: it preserves straight lines and cross-ratios, but cannot measure angles between 3D rays or physical rotations.

Factory calibration stored in Android's `LENS_INTRINSIC_CALIBRATION` is a great baseline, yet autofocus voice-coil actuators shift effective focal length \(f\) with focus distance, OIS shifts \((c_x, c_y)\) by tens of pixels, and custom lenses or wide-angle robotics rigs ship with no factory table at all. **Camera calibration** recovers \((f_x, f_y, c_x, c_y, k_1, k_2)\) directly from images."""
        ),

        // 8.2
        TextbookBlock.Heading("8.2", "The Absolute Conic & Zhang's Closed-Form Solution"),
        TextbookBlock.Prose(
            """Zhengyou Zhang's landmark 2000 algorithm revolutionized robotics by replacing expensive machined 3D calibration cages with an ordinary flat plane (a checkerboard, or even a known rectangle like a book or A4 page) photographed from \(M \ge 3\) distinct orientations.

Recall from Chapter 7 that a plane \(Z_W = 0\) maps to pixels via \(H = [\mathbf{h}_1, \mathbf{h}_2, \mathbf{h}_3] = \lambda K[\mathbf{r}_1, \mathbf{r}_2, \mathbf{t}]\). Because \(\mathbf{r}_1\) and \(\mathbf{r}_2\) are the first two columns of an orthonormal rotation \(R \in SO(3)\), they satisfy \(\mathbf{r}_1^\top \mathbf{r}_2 = 0\) and \(\|\mathbf{r}_1\|^2 = \|\mathbf{r}_2\|^2 = 1\). Substituting \(\mathbf{r}_k = \lambda^{-1} K^{-1}\mathbf{h}_k\) immediately eliminates both the unknown pose \(R\) and scale \(\lambda\):"""
        ),
        TextbookBlock.Equation(
            latex = """\mathbf{h}_1^\top \underbrace{(K^{-\top} K^{-1})}_{\omega} \mathbf{h}_2 = 0, \qquad \mathbf{h}_1^\top \omega \mathbf{h}_1 - \mathbf{h}_2^\top \omega \mathbf{h}_2 = 0""",
            caption = """Zhang's two fundamental linear constraints on the Image of the Absolute Conic (IAC) \(\omega\) per planar view."""
        ),
        TextbookBlock.Diagram(
            svg = ZHANG_IAC_SVG,
            caption = """Each tilted planar view contributes 2 linear constraints on the symmetric \(3\times 3\) matrix \(\omega = K^{-\top}K^{-1}\). With \(M \ge 3\) non-parallel orientations, \(\omega\) is uniquely determined up to scale."""
        ),
        TextbookBlock.Callout(
            kind = CalloutKind.INTUITION,
            title = "Geometric Meaning: Circular Points & the Absolute Conic",
            body = """Every Euclidean plane intersects the plane at infinity along a pair of complex conjugate **circular points** \(\mathbf{I}, \mathbf{J} = [1, \pm i, 0]^\top\) that stay invariant under all rigid motions. Mapping them into the image gives \(H[1, \pm i, 0]^\top = \mathbf{h}_1 \pm i\mathbf{h}_2\), which must lie on the **Image of the Absolute Conic** \(\omega\): \((\mathbf{h}_1 + i\mathbf{h}_2)^\top \omega (\mathbf{h}_1 + i\mathbf{h}_2) = 0\). Separating real and imaginary parts yields Zhang's exact two equations!"""
        ),
        TextbookBlock.Derivation(
            title = """Derive Zhang's Linear System \(V_{\text{IAC}}\mathbf{b} = \mathbf{0}\), Pre-Normalization & Closed-Form \(K\)""",
            steps = listOf(
                DerivationStep(
                    prose = """**1. Vectorize the symmetric IAC \(\omega\) into \(\mathbf{b} \in \mathbb{R}^6\):** Because \(\omega = \omega^\top\) has 6 unique entries (5 when pixel skew \(\gamma = 0 \iff B_{12} = 0\)), any bilinear form \(\mathbf{h}_p^\top \omega \mathbf{h}_q\) is linear in \(\mathbf{b} = [B_{11}, B_{12}, B_{22}, B_{13}, B_{23}, B_{33}]^\top\):""",
                    equationLatex = """\mathbf{h}_p^\top \omega \mathbf{h}_q = \mathbf{v}_{pq}^\top \mathbf{b}, \quad \mathbf{v}_{pq} = \begin{bmatrix} h_{1p}h_{1q} \\ h_{1p}h_{2q}+h_{2p}h_{1q} \\ h_{2p}h_{2q} \\ h_{3p}h_{1q}+h_{1p}h_{3q} \\ h_{3p}h_{2q}+h_{2p}h_{3q} \\ h_{3p}h_{3q} \end{bmatrix}"""
                ),
                DerivationStep(
                    prose = """**2. Pre-normalize pixel coordinates & stack \(M\) views:** Raw pixel homographies mix \(O(10^3)\) and \(O(1)\) entries. Applying a centering/scaling similarity \(S_{\text{norm}}\) with scale \((W+H)/2\) so \(\tilde{H}_i = S_{\text{norm}} H_i\) keeps all entries \(O(1)\). Stack 2 jointly normalized rows per view into \(V_{\text{IAC}}\) and take its smallest right singular vector via direct thin SVD:""",
                    equationLatex = """\begin{bmatrix} \mathbf{v}_{12}(\tilde{H}_i)^\top \\ \mathbf{v}_{11}(\tilde{H}_i)^\top - \mathbf{v}_{22}(\tilde{H}_i)^\top \end{bmatrix} \tilde{\mathbf{b}} = \mathbf{0}, \qquad K = S_{\text{norm}}^{-1}\tilde{K}"""
                ),
                DerivationStep(
                    prose = """**3. Extract \((f_x, f_y, \gamma, c_x, c_y)\) in closed form (Zhang Appendix B):** Flip the sign of \(\tilde{\mathbf{b}}\) if \(B_{11} < 0\) so \(\omega \succ 0\). Equivalent to Cholesky factorization of \(\omega = \lambda K^{-\top}K^{-1}\):""",
                    equationLatex = """v_0 = \frac{B_{12}B_{13} - B_{11}B_{23}}{B_{11}B_{22}-B_{12}^2}, \quad \lambda = B_{33} - \frac{B_{13}^2 + v_0(B_{12}B_{13}-B_{11}B_{23})}{B_{11}}"""
                ),
                DerivationStep(
                    prose = """**4. Un-normalize \(K\) and initialize poses \(T_i \in SE(3)\):** Read off normalized intrinsics below, map back via \(K = S_{\text{norm}}^{-1}\tilde{K}\), and recover every view's extrinsic pose from \((H_i, K)\) via Chapter 7's `decomposePlanarPose`:""",
                    equationLatex = """\alpha = \sqrt{\frac{\lambda}{B_{11}}}, \quad \beta = \sqrt{\frac{\lambda B_{11}}{B_{11}B_{22}-B_{12}^2}}, \quad \gamma = -\frac{B_{12}\alpha^2\beta}{\lambda}, \quad u_0 = \frac{\gamma v_0}{\beta} - \frac{B_{13}\alpha^2}{\lambda}"""
                )
            )
        ),

        // 8.3
        TextbookBlock.Heading("8.3", "Degeneracies & Checkerboards vs. Plain Rectangles"),
        TextbookBlock.Prose(
            """**Degenerate Motion (Parallel Planes):** What happens if you take 5 photos of a poster on a wall while translating your phone left, right, or closer—keeping the camera parallel to the wall? Because \(R_1 = R_2 = \dots = R_M\), every view's columns \(\mathbf{h}_{i1}, \mathbf{h}_{i2}\) are scalar multiples of View 1's columns! Every new photo repeats the exact same two equations on \(\omega\), causing the second-smallest singular value of \(V_{\text{IAC}}\) to collapse toward zero (rank deficiency \(\ge 2\)). You **must** vary the plane's 3D tilt (yaw & pitch) across views.

**4 Corners vs. Interior Checkerboard Grid:** Zhang's closed-form constraints only depend on \(H_i\), so even **4 corners of a book or A4 page** (with known aspect ratio) suffice to recover \(K\) linearly across 3–5 tilted views! However, 4 corners have zero per-view redundancy (8 measurements for 8 homography DOFs), so radial distortion \((k_1, k_2)\) bends the corners into a slightly biased homography without leaving detectable interior residuals. A **checkerboard** (20–35 sub-pixel interior saddle corners) exposes line bowing across the whole sensor, making nonlinear estimation of \((k_1, k_2)\) sharply observable."""
        ),
        TextbookBlock.LabCheckpoint(
            title = "Break Zhang's Solver with Parallel Planes & Fix It with Schur-LM",
            prompt = """Open the **Virtual Rig** tab!
• Tap **Parallel!** to replace the dataset with 4 pure-translation views and watch `κ(V)` explode into degeneracy.
• Tap **5 Varied** and dial up radial barrel distortion `k₁ = -0.25`: see how closed-form Zhang leaves red residual vectors while **Schur-LM** collapses them into green sub-pixel dots and recovers `fx, fy, cx, cy, k₁, k₂`!""",
            buttonLabel = "Launch Virtual Rig",
            targetLabKey = "sandbox"
        ),

        // 8.4
        TextbookBlock.Heading("8.4", """Nonlinear Refinement: Schur-Complement Levenberg–Marquardt on \(SO(3)\times\mathbb{R}^3\)"""),
        TextbookBlock.Prose(
            """Zhang's closed-form solution minimizes an *algebraic* distance on \(\omega\) and assumes zero lens distortion (\(k_1 = k_2 = 0\)). Under real wide-angle phone lenses, radial barrel distortion shifts outer corners by 5–20 pixels, biasing closed-form \(K\). After initializing \((k_1, k_2)\) via linear least squares (Zhang 2000, §3.3), we reach Maximum-Likelihood accuracy by refining intrinsics \(\mathbf{k} = [f_x, f_y, c_x, c_y, k_1, k_2]^\top\) (plus optional tangential \(p_1, p_2\)) jointly with all \(M\) plane poses \(\{R_i, \mathbf{t}_i\}_{i=1}^M\) via Schur-complement bundle adjustment (Triggs et al. 2000) with Nielsen (1999) trust-region damping:"""
        ),
        TextbookBlock.Equation(
            latex = """\min_{\mathbf{k},\, \{R_i \in SO(3),\, \mathbf{t}_i \in \mathbb{R}^3\}} \sum_{i=1}^M \sum_{j=1}^N \left\| \pi\!\left(R_i \mathbf{P}_j + \mathbf{t}_i;\, K, k_1, k_2\right) - \mathbf{u}_{ij} \right\|_2^2""",
            caption = "Maximum-Likelihood bundle adjustment objective for camera calibration."
        ),
        TextbookBlock.Diagram(
            svg = SCHUR_HESSIAN_SVG,
            caption = """Each view's pose \(T_i\) only affects its own image points, so the pose Hessian sub-block \(V = \mathrm{diag}(V_1, \dots, V_M)\) is block-diagonal. Eliminating \(V\) via the Schur complement reduces every LM step to a single \(6\times 6\) matrix \(S\)."""
        ),
        TextbookBlock.Derivation(
            title = """Analytical \(SO(3)\times\mathbb{R}^3\) Jacobians & Schur-Complement Elimination""",
            steps = listOf(
                DerivationStep(
                    prose = """**1. Perturb each pose on the product manifold \(SO(3) \times \mathbb{R}^3\):** Rather than coupling rotation and translation through \(\mathrm{Exp}_{SE(3)}\) (Chapter 6), we retract each pose cleanly as \(R_i \leftarrow \exp([\delta\boldsymbol{\phi}_i]_\times) R_i\) and \(\mathbf{t}_i \leftarrow \mathbf{t}_i + \delta\mathbf{t}_i\)—avoiding Euler singularities while decoupling the \(3\times 3\) translation Jacobian. Letting \(\mathbf{q} = R_i\mathbf{P}_j\), the camera-frame point \(\mathbf{p}_c = \mathbf{q} + \mathbf{t}_i\) varies linearly as:""",
                    equationLatex = """\delta\mathbf{p}_c = \delta\boldsymbol{\phi}_i \times \mathbf{q} + \delta\mathbf{t}_i = \begin{bmatrix} -[\mathbf{q}]_\times & I_3 \end{bmatrix} \begin{bmatrix} \delta\boldsymbol{\phi}_i \\ \delta\mathbf{t}_i \end{bmatrix}"""
                ),
                DerivationStep(
                    prose = """**2. Chain rule through projection and radial distortion:** With \((x, y) = (X/Z, Y/Z)\), \(r^2 = x^2+y^2\), \(d = 1 + k_1 r^2 + k_2 r^4\), and \(d' = k_1 + 2k_2 r^2\), the exact analytical derivatives are:""",
                    equationLatex = """\frac{\partial(x_d,y_d)}{\partial(x,y)} = \begin{bmatrix} d + 2x^2 d' & 2xy d' \\ 2xy d' & d + 2y^2 d' \end{bmatrix}, \qquad \frac{\partial(u,v)}{\partial(k_1,k_2)} = \begin{bmatrix} f_x x r^2 & f_x x r^4 \\ f_y y r^2 & f_y y r^4 \end{bmatrix}"""
                ),
                DerivationStep(
                    prose = """**3. Eliminate per-view pose blocks via the Schur Complement:** With Levenberg–Marquardt damping \(\mu\) on diagonals of \(U\) and each \(6\times 6\) block \(V_i\), solve \(V_i Y_i = W_i^\top\) and \(V_i \mathbf{z}_i = \mathbf{g}_{p,i}\) per view to get a tiny \(6\times 6\) intrinsics solve:""",
                    equationLatex = """\left(U - \sum_{i=1}^M W_i V_i^{-1} W_i^\top\right) \delta\mathbf{k} = \mathbf{g}_k - \sum_{i=1}^M W_i V_i^{-1} \mathbf{g}_{p,i}, \qquad \delta\mathbf{p}_i = \mathbf{z}_i - Y_i \delta\mathbf{k}"""
                )
            )
        ),

        // 8.5
        TextbookBlock.Heading("8.5", "Targetless Self-Calibration: Pure Camera Rotation"),
        TextbookBlock.Prose(
            """What if you have **no checkerboard and no known rectangle** at all? When you rotate your phone in place about its optical center (\(\mathbf{t} \approx \mathbf{0}\), e.g., panning across a textured room or outdoor skyline), every 3D point regardless of depth obeys the **infinite homography** \(H_i = K R_i K^{-1}\) (with \(\det H_i = +1\) once scale-normalized).

Detecting **Shi-Tomasi corners** (Shi & Tomasi 1994), matching zero-mean normalized patches (**ZNCC**), and fitting \(H_i\) with adaptive **RANSAC** (Fischler & Bolles 1981) gives a targetless measurement of \(H_i\). Conjugating the Dual Image of the Absolute Conic \(\omega^* = K K^\top\) (Hartley & Zisserman 2004, §19.6) cancels \(R_i R_i^\top = I\) cleanly:"""
        ),
        TextbookBlock.Equation(
            latex = """H_i \omega^* H_i^\top = (K R_i K^{-1})(K K^\top)(K^{-\top} R_i^\top K^\top) = K (R_i R_i^\top) K^\top = \omega^*""",
            caption = """Conjugate-rotation self-calibration: for centered square pixels (\(c_x = W/2,\; c_y = H/2\)), this gives 6 linear equations per rotated pair in the single unknown \(f^2\)!"""
        ),
        TextbookBlock.Callout(
            kind = CalloutKind.HARDWARE,
            title = "Three Ways to Calibrate Your Phone Live",
            body = """The **Camera2 Lab** lets you benchmark **all three methods** side-by-side against your phone's factory `LENS_INTRINSIC_CALIBRATION`:
• **Any Plane (Zero Props):** Drag 4 corners on 3–5 angled photos of a book or A4 sheet → fast closed-form Zhang \(K\).
• **Checkerboard (Guided Sub-Pixel Snap):** Aim at a checkerboard on any laptop/tablet screen or paper, align just the 4 outermost inner corners → our Förstner gradient-orthogonality refiner automatically snaps all 24–35 interior saddle points to sub-pixel accuracy and runs full Schur-LM for \((K, k_1, k_2)\).
• **Pure Rotation (Targetless):** Stand 2–5 m from a textured wall/room, lock an Anchor frame, pan/tilt 12°–25° in place → Shi-Tomasi + ZNCC + RANSAC recovers \(f\) and your exact \(SO(3)\) rotation angle \(\theta\) with zero props!"""
        ),
        TextbookBlock.LabCheckpoint(
            title = "Calibrate Your Phone Camera Three Ways",
            prompt = """Launch the **3-Mode Camera2 Lab**! Compare your own calibrated `fx, fy, cx, cy, HFOV` (and `k₁, k₂` in Checkerboard mode) directly against Android Camera2's factory intrinsics.""",
            buttonLabel = "Launch 3-Mode Camera2 Lab",
            targetLabKey = "camera_lab"
        )
    ),
    selfChecks = listOf(
        SelfCheckQuestion(
            question = """Why are \(M \ge 3\) planar views with distinct 3D orientations required for Zhang's closed-form solution, and what breaks if you only translate parallel to the board?""",
            answer = """The symmetric \(3\times 3\) IAC \(\omega = K^{-\top}K^{-1}\) has 5 degrees of freedom up to scale (4 if skew \(\gamma = 0\)). Each planar view provides 2 linear constraints, so 3 views give \(6 \ge 5\) equations. If all views share the same rotation \(R\) (pure translation), their homography columns \(\mathbf{h}_1, \mathbf{h}_2\) remain collinear across views, so every additional view repeats the exact same two equations and \(V_{\text{IAC}}\) stays rank-deficient."""
        ),
        SelfCheckQuestion(
            question = """Why can 4 corners of an A4 page recover \(K\) via Zhang's closed-form solver, yet struggle to recover radial lens distortion \((k_1, k_2)\)?""",
            answer = """Four point correspondences provide 8 equations for an 8-DOF homography \(H_i\) with zero excess degrees of freedom: radial bending of the 4 corners is absorbed straight into a slightly warped homography leaving 0.00 px residual! A checkerboard adds 20–35 interior corners that must remain collinear in undistorted space, exposing radial bowing across the sensor so Levenberg–Marquardt can separate \((k_1, k_2)\) from perspective."""
        ),
        SelfCheckQuestion(
            question = """In Pure-Rotation self-calibration (\(H = KRK^{-1}\)), why should you aim at distant objects (2–5 m away) rather than a coffee mug 25 cm from the lens?""",
            answer = """The general planar homography contains a translation parallax term \(K(R - \mathbf{t}\mathbf{n}^\top/d)K^{-1}\). Handheld rotation always introduces a small wrist lever arm (\(\|\mathbf{t}\| \approx 2\text{--}4\text{ cm}\)). When scene depth \(d\) is large (\(d \gg \|\mathbf{t}\|\)), the parallax ratio \(\|\mathbf{t}\|/d \to 0\), making \(H \approx K R K^{-1}\) hold accurately across the entire 3D room."""
        )
    )
)
