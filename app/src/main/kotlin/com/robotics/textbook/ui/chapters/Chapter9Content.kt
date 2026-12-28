package com.robotics.textbook.ui.chapters

import com.robotics.textbook.ui.components.CalloutKind
import com.robotics.textbook.ui.components.DerivationStep
import com.robotics.textbook.ui.components.NotationItem
import com.robotics.textbook.ui.components.SelfCheckQuestion
import com.robotics.textbook.ui.components.TextbookBlock
import com.robotics.textbook.ui.components.TextbookChapter

private val EPIPOLAR_GEOMETRY_SVG = """
<svg viewBox="0 0 360 185" xmlns="http://www.w3.org/2000/svg">
  <rect x="0" y="0" width="360" height="185" fill="#0B101B" rx="8"/>
  <!-- Epipolar plane triangle fill -->
  <polygon points="55,148 305,148 188,24" fill="rgba(56,189,248,0.10)" stroke="#38BDF8" stroke-width="1.2" stroke-dasharray="4,3"/>
  <!-- Baseline C1 - C2 (in Cam 1 frame: B = -R^T t) -->
  <line x1="55" y1="148" x2="305" y2="148" stroke="#F43F5E" stroke-width="2.2"/>
  <text x="180" y="165" text-anchor="middle" fill="#F43F5E" font-size="9.5" font-family="monospace">Baseline B = −Rᵀt (C₁ → C₂)</text>
  <!-- Left & Right Image Planes -->
  <polygon points="88,72 132,88 132,162 88,146" fill="rgba(56,189,248,0.16)" stroke="#38BDF8" stroke-width="1.6"/>
  <polygon points="272,72 228,88 228,162 272,146" fill="rgba(251,191,36,0.16)" stroke="#FBBF24" stroke-width="1.6"/>
  <!-- Exact epipolar lines l1 through (e1=(128,148), u1=(112,94.9)) and l2 through (e2=(232,148), u2=(248,87.6)) -->
  <line x1="108.5" y1="83.2" x2="128" y2="148" stroke="#10B981" stroke-width="2"/>
  <line x1="249.3" y1="82.8" x2="232" y2="148" stroke="#10B981" stroke-width="2"/>
  <text x="90" y="66" fill="#38BDF8" font-size="9.5" font-family="monospace">Image 1</text>
  <text x="234" y="66" fill="#FBBF24" font-size="9.5" font-family="monospace">Image 2</text>
  <!-- Rays C1->X and C2->X -->
  <line x1="55" y1="148" x2="188" y2="24" stroke="#38BDF8" stroke-width="1.6"/>
  <line x1="305" y1="148" x2="188" y2="24" stroke="#FBBF24" stroke-width="1.6"/>
  <!-- 3D Point X -->
  <circle cx="188" cy="24" r="4.5" fill="#10B981"/>
  <text x="196" y="27" fill="#10B981" font-size="10.5" font-family="monospace">X ∈ ℝ³ (parallax α)</text>
  <!-- Projected pixels u1, u2 on exact rays -->
  <circle cx="112.0" cy="94.9" r="3.8" fill="#38BDF8"/>
  <text x="94" y="96" fill="#F8FAFC" font-size="9.5" font-family="monospace">u₁</text>
  <circle cx="248.0" cy="87.6" r="3.8" fill="#FBBF24"/>
  <text x="255" y="90" fill="#F8FAFC" font-size="9.5" font-family="monospace">u₂</text>
  <!-- Epipoles e1, e2 -->
  <circle cx="128" cy="148" r="3.8" fill="#F43F5E"/>
  <text x="115" y="142" fill="#F43F5E" font-size="9.5" font-family="monospace">e₁</text>
  <circle cx="232" cy="148" r="3.8" fill="#F43F5E"/>
  <text x="236" y="142" fill="#F43F5E" font-size="9.5" font-family="monospace">e₂</text>
  <text x="243" y="128" fill="#10B981" font-size="9.5" font-family="monospace">l₂ = Fu₁</text>
  <!-- Camera Centers -->
  <circle cx="55" cy="148" r="4.5" fill="#F8FAFC"/>
  <text x="34" y="165" fill="#38BDF8" font-size="10" font-family="monospace">C₁</text>
  <circle cx="305" cy="148" r="4.5" fill="#F8FAFC"/>
  <text x="299" y="165" fill="#FBBF24" font-size="10" font-family="monospace">C₂</text>
</svg>
""".trimIndent()

private val CHEIRALITY_4FOLD_SVG = """
<svg viewBox="0 0 360 155" xmlns="http://www.w3.org/2000/svg">
  <rect x="0" y="0" width="360" height="155" fill="#0B101B" rx="8"/>
  <!-- 4 panels: 1 valid (green), 3 invalid (red) -->
  <!-- Panel 1: Valid (Z1>0, Z2>0) -->
  <g transform="translate(8,12)">
    <rect x="0" y="0" width="80" height="130" rx="6" fill="rgba(16,185,129,0.12)" stroke="#10B981" stroke-width="1.5"/>
    <circle cx="40" cy="24" r="4" fill="#10B981"/>
    <line x1="18" y1="92" x2="40" y2="24" stroke="#38BDF8" stroke-width="1.2"/>
    <line x1="62" y1="92" x2="40" y2="24" stroke="#FBBF24" stroke-width="1.2"/>
    <polygon points="10,92 26,92 18,78" fill="none" stroke="#38BDF8" stroke-width="1.4"/>
    <polygon points="54,92 70,92 62,78" fill="none" stroke="#FBBF24" stroke-width="1.4"/>
    <text x="8" y="112" fill="#10B981" font-size="9" font-family="monospace">Z₁&gt;0, Z₂&gt;0 ✓</text>
    <text x="16" y="124" fill="#CBD5E1" font-size="8.5" font-family="monospace">(R₁, +t)</text>
  </g>
  <!-- Panel 2: Both behind -->
  <g transform="translate(96,12)">
    <rect x="0" y="0" width="80" height="130" rx="6" fill="rgba(244,63,94,0.08)" stroke="#475569" stroke-width="1.1"/>
    <polygon points="10,48 26,48 18,34" fill="none" stroke="#38BDF8" stroke-width="1.3"/>
    <polygon points="54,48 70,48 62,34" fill="none" stroke="#FBBF24" stroke-width="1.3"/>
    <line x1="18" y1="48" x2="40" y2="96" stroke="#64748B" stroke-width="1.1" stroke-dasharray="3,2"/>
    <line x1="62" y1="48" x2="40" y2="96" stroke="#64748B" stroke-width="1.1" stroke-dasharray="3,2"/>
    <circle cx="40" cy="96" r="3.5" fill="#F43F5E"/>
    <text x="8" y="112" fill="#F43F5E" font-size="9" font-family="monospace">Z₁&lt;0, Z₂&lt;0 ✗</text>
    <text x="16" y="124" fill="#94A3B8" font-size="8.5" font-family="monospace">(R₁, −t)</text>
  </g>
  <!-- Panel 3: Twisted 1 -->
  <g transform="translate(184,12)">
    <rect x="0" y="0" width="80" height="130" rx="6" fill="rgba(244,63,94,0.08)" stroke="#475569" stroke-width="1.1"/>
    <polygon points="10,92 26,92 18,78" fill="none" stroke="#38BDF8" stroke-width="1.3"/>
    <polygon points="54,42 70,42 62,56" fill="none" stroke="#FBBF24" stroke-width="1.3"/>
    <circle cx="40" cy="24" r="3.5" fill="#F43F5E"/>
    <line x1="18" y1="92" x2="40" y2="24" stroke="#38BDF8" stroke-width="1.1"/>
    <line x1="62" y1="42" x2="40" y2="24" stroke="#64748B" stroke-width="1.1" stroke-dasharray="3,2"/>
    <text x="8" y="112" fill="#F43F5E" font-size="9" font-family="monospace">Z₁&gt;0, Z₂&lt;0 ✗</text>
    <text x="16" y="124" fill="#94A3B8" font-size="8.5" font-family="monospace">(R₂, +t)</text>
  </g>
  <!-- Panel 4: Twisted 2 -->
  <g transform="translate(272,12)">
    <rect x="0" y="0" width="80" height="130" rx="6" fill="rgba(244,63,94,0.08)" stroke="#475569" stroke-width="1.1"/>
    <polygon points="10,42 26,42 18,56" fill="none" stroke="#38BDF8" stroke-width="1.3"/>
    <polygon points="54,92 70,92 62,78" fill="none" stroke="#FBBF24" stroke-width="1.3"/>
    <circle cx="40" cy="24" r="3.5" fill="#F43F5E"/>
    <line x1="18" y1="42" x2="40" y2="24" stroke="#64748B" stroke-width="1.1" stroke-dasharray="3,2"/>
    <line x1="62" y1="92" x2="40" y2="24" stroke="#FBBF24" stroke-width="1.1"/>
    <text x="8" y="112" fill="#F43F5E" font-size="9" font-family="monospace">Z₁&lt;0, Z₂&gt;0 ✗</text>
    <text x="16" y="124" fill="#94A3B8" font-size="8.5" font-family="monospace">(R₂, −t)</text>
  </g>
</svg>
""".trimIndent()

val CHAPTER_9_TEXTBOOK = TextbookChapter(
    number = 9,
    title = "Epipolar Geometry (E, F) & DLT Triangulation",
    subtitle = "How two overlapping camera views unlock 3D scene structure: the Essential and Fundamental matrices, Hartley's normalized 8-point algorithm with Sampson RANSAC, 4-fold cheirality disambiguation, and linear DLT triangulation.",
    prerequisites = "Chapter 6 (pinhole K, SE(3)), Chapter 7 (projective lines l ∈ P², Hartley normalization, DLT), and Chapter 8 (calibrated K, Shi-Tomasi + ZNCC feature matching).",
    notation = listOf(
        NotationItem("""E = [\mathbf{t}]_\times R""", """**Essential Matrix** (calibrated normalized rays): 5 DOF, singular values \((\sigma, \sigma, 0)\)."""),
        NotationItem("""F = K_2^{-\top} E K_1^{-1}""", """**Fundamental Matrix** (raw pixels): 7 DOF, strictly rank-2 (\(\det F = 0\))."""),
        NotationItem("""\mathbf{l}_2 = F\tilde{\mathbf{u}}_1""", """**Epipolar line** in Image 2 induced by pixel \(\mathbf{u}_1\) in Image 1; every match satisfies \(\tilde{\mathbf{u}}_2^\top \mathbf{l}_2 = 0\)."""),
        NotationItem("""\mathbf{e}_1,\; \mathbf{e}_2""", """**Epipoles** (projection of each camera center into the other image): \(F\mathbf{e}_1 = \mathbf{0}\), \(F^\top\mathbf{e}_2 = \mathbf{0}\)."""),
        NotationItem("""d_{\text{Sampson}}^2""", """First-order geometric squared reprojection error used inside 8-point RANSAC."""),
        NotationItem("""\alpha""", """**Parallax / triangulation angle** between the two camera rays meeting at 3D landmark \(\mathbf{X}\).""")
    ),
    blocks = listOf(
        // 9.1
        TextbookBlock.Heading("9.1", "Beyond Planes: The Epipolar Constraint & 1D Line Search"),
        TextbookBlock.Prose(
            """In Chapters 7 and 8, a single \(3\times 3\) homography \(H\) warped pixels between two views—but *only* when the scene was flat or the camera rotated in place without translating. In a general 3D world (a cluttered desk, a hallway, a street), nearby objects shift far more pixels than distant mountains as your camera translates sideways! That depth-dependent shift is **stereo parallax**, and it is the entire reason two views can reconstruct 3D space.

Even though a pixel \(\mathbf{u}_1\) in View 1 no longer determines a unique pixel in View 2 (because its depth \(Z_1\) is unknown), the back-projected 3D ray from camera center \(\mathbf{C}_1\) through \(\mathbf{u}_1\) projects onto a **single straight line \(\mathbf{l}_2\)** in View 2! Together, \(\mathbf{C}_1\), \(\mathbf{C}_2\), and the 3D landmark \(\mathbf{X}\) span a single **epipolar plane**, slicing the two image planes along the conjugate **epipolar lines** \(\mathbf{l}_1, \mathbf{l}_2\). All epipolar lines in an image radiate out of one point—the **epipole** \(\mathbf{e}_1\) or \(\mathbf{e}_2\) (where the baseline pierces the image plane)."""
        ),
        TextbookBlock.Diagram(
            svg = EPIPOLAR_GEOMETRY_SVG,
            caption = "The coplanarity of rays C₁→X, C₂→X, and baseline B = −Rᵀt (C₁→C₂) confines the matching pixel u₂ to the 1D epipolar line l₂ = Fu₁ passing through epipole e₂."
        ),

        // 9.2
        TextbookBlock.Heading("9.2", "Essential (E) vs. Fundamental (F) Matrices"),
        TextbookBlock.Prose(
            """Let Camera 1 define the world frame (\(T_{1W} = [I \mid \mathbf{0}]\)) and let Camera 2 have relative pose \(T_{21} = [R \mid \mathbf{t}] \in SE(3)\), so any 3D point transforms as \(\mathbf{X}_2 = R\mathbf{X}_1 + \mathbf{t}\). Because \(\mathbf{X}_2\), \(\mathbf{t}\), and \(R\mathbf{X}_1\) lie in the same epipolar plane, their scalar triple product vanishes identically (Longuet-Higgins 1981):"""
        ),
        TextbookBlock.Equation(
            latex = """\hat{\mathbf{x}}_2^\top \underbrace{([\mathbf{t}]_\times R)}_{E} \hat{\mathbf{x}}_1 = 0, \qquad \tilde{\mathbf{u}}_2^\top \underbrace{(K_2^{-\top} E K_1^{-1})}_{F} \tilde{\mathbf{u}}_1 = 0""",
            caption = "Left: calibrated Essential constraint on normalized rays x̂ = K⁻¹ũ. Right: uncalibrated Fundamental constraint in pixels."
        ),
        TextbookBlock.Callout(
            kind = CalloutKind.INTUITION,
            title = "Degrees of Freedom: Why E Has 5 DOF and F Has 7 DOF",
            body = """• **Essential Matrix \(E = [\mathbf{t}]_\times R\) (5 DOF):** 3 DOF for rotation \(R \in SO(3)\) + 2 DOF for translation *direction* \(\hat{\mathbf{t}} \in S^2\). Because multiplying \(\mathbf{t}\) by any positive scalar leaves \(\hat{\mathbf{x}}_2^\top E \hat{\mathbf{x}}_1 = 0\) unchanged, **monocular two-view geometry can NEVER observe metric scale \(\|\mathbf{t}\|\)**—a 10 cm tabletop and a 10 m canyon produce identical images! (We recover metric scale by fusing IMU acceleration in Chapter 10.)
• **Fundamental Matrix \(F\) (7 DOF):** A \(3\times 3\) matrix up to scale has 8 DOF, minus 1 constraint from \(\det(F) = 0\) (rank-2, since \([\mathbf{t}]_\times\) is singular), leaving **7 DOF**."""
        ),

        // 9.3
        TextbookBlock.Heading("9.3", "Hartley Normalized 8-Point Algorithm & Sampson RANSAC"),
        TextbookBlock.Prose(
            """Notice that the pixel epipolar equation \(\tilde{\mathbf{u}}_2^\top F \tilde{\mathbf{u}}_1 = 0\) is **purely linear** in the 9 entries of \(F\)! Stacking \(N \ge 8\) correspondences gives an \(N\times 9\) homogeneous system \(A\mathbf{f} = \mathbf{0}\) solved just like Chapter 7's DLT—with two crucial upgrades from **Hartley (1997)**: **isotropic normalization** (preventing \(10^8\) conditioning blow-up) and **SVD rank-2 enforcement** (zeroing \(\sigma_3 \to 0\) so all epipolar lines meet cleanly at a single epipole), wrapped inside adaptive **RANSAC** (Fischler & Bolles 1981)."""
        ),
        TextbookBlock.Derivation(
            title = "Derive the Normalized 8-Point System, Rank-2 Projection & Sampson Error",
            steps = listOf(
                DerivationStep(
                    prose = """**1. Expand \(\tilde{\mathbf{u}}_2^\top F \tilde{\mathbf{u}}_1 = 0\) into a linear row in \(\mathbf{f} \in \mathbb{R}^9\):** After Hartley-normalizing both point sets via \(T_1, T_2\) to centroid \((0,0)\) and mean radius \(\sqrt{2}\), each correspondence \((\hat{x}_1, \hat{y}_1) \leftrightarrow (\hat{x}_2, \hat{y}_2)\) contributes one row:""",
                    equationLatex = """\begin{bmatrix} \hat{x}_2\hat{x}_1 & \hat{x}_2\hat{y}_1 & \hat{x}_2 & \hat{y}_2\hat{x}_1 & \hat{y}_2\hat{y}_1 & \hat{y}_2 & \hat{x}_1 & \hat{y}_1 & 1 \end{bmatrix} \hat{\mathbf{f}} = 0"""
                ),
                DerivationStep(
                    prose = """**2. Enforce \(\mathrm{rank}(F) = 2\) via Frobenius-optimal SVD projection:** The smallest right singular vector of \(A\) (via direct thin SVD) gives a full-rank \(\hat{F}_0 = U\,\mathrm{diag}(\sigma_1, \sigma_2, \sigma_3)\,V^\top\). Setting \(\sigma_3 = 0\) finds the closest rank-2 matrix in Frobenius norm, then un-normalizes back to pixel space:""",
                    equationLatex = """\hat{F} = U\,\mathrm{diag}(\sigma_1, \sigma_2, 0)\,V^\top, \qquad F = T_2^\top \hat{F} T_1"""
                ),
                DerivationStep(
                    prose = """**3. Score RANSAC inliers with Sampson geometric distance:** Raw algebraic residual \(|\tilde{\mathbf{u}}_2^\top F \tilde{\mathbf{u}}_1|\) is scale-dependent and biased toward high-gradient regions. Dividing by the squared gradient norm of the epipolar constraint yields the first-order pixel reprojection error (Hartley & Zisserman 2004, §11.4.3):""",
                    equationLatex = """d_{\text{Sampson}}^2(\mathbf{u}_1, \mathbf{u}_2; F) = \frac{(\tilde{\mathbf{u}}_2^\top F \tilde{\mathbf{u}}_1)^2}{(F\tilde{\mathbf{u}}_1)_x^2 + (F\tilde{\mathbf{u}}_1)_y^2 + (F^\top\tilde{\mathbf{u}}_2)_x^2 + (F^\top\tilde{\mathbf{u}}_2)_y^2}"""
                )
            )
        ),

        // 9.4
        TextbookBlock.Heading("9.4", "4-Fold Essential Decomposition, Cheirality & DLT Triangulation"),
        TextbookBlock.Prose(
            """Once we know \(K\) (from Chapter 8 or factory Camera2 calibration), we upgrade \(F \to E = K_2^\top F K_1\) and project onto the Essential manifold by clamping its singular values to \((1, 1, 0)\). Factoring \(E = U\,\mathrm{diag}(1, 1, 0)\,V^\top\) (with \(\det U = \det V = +1\)) using the \(90^\circ\) Z-rotation matrix \(W\) yields **exactly four twisted-pair candidate poses** \((R, \hat{\mathbf{t}})\) (Hartley & Zisserman 2004, §9.6.2):"""
        ),
        TextbookBlock.Equation(
            latex = """W = \begin{bmatrix} 0 & -1 & 0 \\ 1 & 0 & 0 \\ 0 & 0 & 1 \end{bmatrix}, \qquad R \in \{U W V^\top,\; U W^\top V^\top\}, \qquad \hat{\mathbf{t}} \in \{+\mathbf{u}_3,\; -\mathbf{u}_3\}""",
            caption = "Hartley & Zisserman's 4-fold Essential Matrix factorization: 2 candidate rotations × 2 baseline signs."
        ),
        TextbookBlock.Diagram(
            svg = CHEIRALITY_4FOLD_SVG,
            caption = "Only 1 of the 4 candidate poses places triangulated 3D landmarks strictly in front of BOTH cameras (Z₁ > 0 and Z₂ > 0). The other three place points behind one or both cameras."
        ),
        TextbookBlock.Derivation(
            title = "Linear 4×4 DLT Triangulation & Proof of the 4-Fold Factorization",
            steps = listOf(
                DerivationStep(
                    prose = """**1. Verify \(E = [\pm\mathbf{u}_3]_\times (U W^{\pm 1} V^\top)\):** Since \([\mathbf{u}_3]_\times = U [\mathbf{e}_3]_\times U^\top\) and \([\mathbf{e}_3]_\times W = -\mathrm{diag}(1, 1, 0)\), we obtain:""",
                    equationLatex = """[\mathbf{u}_3]_\times (U W V^\top) = U \left([\mathbf{e}_3]_\times W\right) V^\top = -U\,\mathrm{diag}(1,1,0)\,V^\top = -E"""
                ),
                DerivationStep(
                    prose = """**2. Linear 4×4 DLT (and Optimal §12.5) Triangulation:** Given candidate pose \(P_1 = [I \mid \mathbf{0}]\), \(P_2 = [R \mid \mathbf{t}]\) and undistorted normalized rays \(\mathbf{x}_1 = (x_1, y_1)\), \(\mathbf{x}_2 = (x_2, y_2)\), the cross-product equations \(\tilde{\mathbf{x}}_k \times (P_k \tilde{\mathbf{X}}) = \mathbf{0}\) stack into a \(4\times 4\) homogeneous system whose smallest right singular vector gives \(\tilde{\mathbf{X}} = [X, Y, Z, W]^\top\) (for exact Maximum-Likelihood pixel optimality under noise, `:core-math` also implements Hartley & Zisserman's degree-6 polynomial optimal triangulation `triangulateOptimalHZ` from §12.5):""",
                    equationLatex = """\begin{bmatrix} x_1 \mathbf{p}_{1,3}^\top - \mathbf{p}_{1,1}^\top \\ y_1 \mathbf{p}_{1,3}^\top - \mathbf{p}_{1,2}^\top \\ x_2 \mathbf{p}_{2,3}^\top - \mathbf{p}_{2,1}^\top \\ y_2 \mathbf{p}_{2,3}^\top - \mathbf{p}_{2,2}^\top \end{bmatrix} \tilde{\mathbf{X}} = \mathbf{0} \implies \mathbf{X}_1 = \frac{1}{W}\begin{bmatrix} X \\ Y \\ Z \end{bmatrix}"""
                ),
                DerivationStep(
                    prose = """**3. Cheirality Vote:** Compute \(\mathbf{X}_2 = R\mathbf{X}_1 + \mathbf{t}\) for all inlier correspondences and count how many satisfy \(Z_1 > 0 \land Z_2 > 0\). The unique physical pose wins with ~100% of inliers!"""
                )
            )
        ),
        TextbookBlock.LabCheckpoint(
            title = "Explore Epipolar Lines, Focus of Expansion & 3D Triangulation",
            prompt = """Open the **Epipolar Sandbox**!
• Tap or drag anywhere in the Left image to sweep the live **epipolar line \(\mathbf{l}_2 = F\tilde{\mathbf{u}}_1\)** across the Right image.
• Slide **Forward Motion \(B_z\)** up to watch the **epipole \(\mathbf{e}_2\)** enter the image center (Focus of Expansion!).
• Switch to **3D Stereo Scene** to orbit both camera frustums, epipolar rays, and the DLT-triangulated 3D point cloud in OpenGL!""",
            buttonLabel = "Launch Epipolar Sandbox",
            targetLabKey = "sandbox"
        ),

        // 9.5
        TextbookBlock.Heading("9.5", "Baseline Parallax & Depth Uncertainty"),
        TextbookBlock.Prose(
            """Why did Chapter 8 ask you to rotate in place (\(\mathbf{t} = \mathbf{0}\)), whereas Chapter 9 requires you to **sidestep sideways**? For a stereo pair with baseline \(B = \|\mathbf{t}\|\), focal length \(f\), and pixel disparity \(d = u_1 - u_2 = f B / Z\), differentiating gives the fundamental stereo depth-error law:"""
        ),
        TextbookBlock.Equation(
            latex = """Z = \frac{f\,B}{d} \implies \sigma_Z \approx \frac{Z^2}{f\,B}\,\sigma_d \propto \frac{1}{\sin\alpha}""",
            caption = """Triangulation depth error grows quadratically with distance \(Z\) and inversely with baseline \(B\) (and ray parallax angle \(\alpha\))."""
        ),
        TextbookBlock.Callout(
            kind = CalloutKind.HARDWARE,
            title = "Two-View 3D Reconstruction Tips on Your Phone",
            body = """In the **Live Stereo 3D** lab, your Android smartphone runs a complete Structure-from-Motion (SfM) pipeline (Shi-Tomasi → ZNCC → 8-Point Sampson RANSAC → \(E \to SE(3)\) Cheirality → DLT Triangulation → OpenGL 3D Cloud):
• **Aim at a 3D textured scene** 0.8–2.5 m away (books on a desk, coffee mug + monitor, plants, bookshelf).
• **Sidestep 15–30 cm sideways** between View 1 and View 2 (aiming slightly inward at the same object). Avoid pure rotation (\(\alpha < 2^\circ\)), which collapses parallax and makes depth ill-conditioned!"""
        ),
        TextbookBlock.LabCheckpoint(
            title = "Reconstruct a Real 3D Point Cloud from Two Phone Photos",
            prompt = """Launch the **Live Stereo 3D Lab**! Capture View 1, sidestep 15–30 cm sideways, capture View 2, then tap anywhere on Photo 1 to inspect live **epipolar lines** on Photo 2 and flip to **3D Point Cloud** to orbit your real triangulated scene in OpenGL!""",
            buttonLabel = "Launch Live Stereo 3D Lab",
            targetLabKey = "stereo_lab"
        )
    ),
    selfChecks = listOf(
        SelfCheckQuestion(
            question = """Why does a planar scene (all 3D points on a flat wall) make the 8-point Fundamental Matrix algorithm degenerate, even when the camera translates sideways?""",
            answer = """On a single plane, every point pair satisfies \(\tilde{\mathbf{u}}_2 \sim H\tilde{\mathbf{u}}_1\), so for **any** skew-symmetric matrix \([\mathbf{a}]_\times\), the matrix \(F = [\mathbf{a}]_\times H\) satisfies \(\tilde{\mathbf{u}}_2^\top F \tilde{\mathbf{u}}_1 = \tilde{\mathbf{u}}_2^\top (\mathbf{a} \times \tilde{\mathbf{u}}_2) = 0\)! That gives a 2-parameter family of valid \(F\) matrices (rank of \(A\) drops below 8), so 8-point \(F\) requires **non-coplanar 3D structure** across multiple depths."""
        ),
        SelfCheckQuestion(
            question = """When you drive straight forward down a highway (pure forward translation \(B_z > 0, B_x = 0\)), where do the epipoles \(\mathbf{e}_1, \mathbf{e}_2\) appear in the image?""",
            answer = """Right at the vanishing point of forward motion—the **Focus of Expansion (FOE)** near the image center! All epipolar lines radiate outward like spokes from the FOE, and optical flow vectors stream radially away from it."""
        ),
        SelfCheckQuestion(
            question = """Why can monocular two-view SfM recover the exact 3D shape of a scene (all relative depth ratios and angles), yet never tell you whether you stepped 20 cm or 20 meters sideways?""",
            answer = """In the epipolar constraint \(\hat{\mathbf{x}}_2^\top [\mathbf{t}]_\times R \hat{\mathbf{x}}_1 = 0\) and projection \(P_2 = [R \mid \mathbf{t}]\), scaling both \(\mathbf{t} \to s\,\mathbf{t}\) and every 3D point \(\mathbf{X}_i \to s\,\mathbf{X}_i\) leaves every single pixel projection \((X/Z, Y/Z)\) strictly unchanged. Recovering the metric scale factor \(s\) requires an external metric sensor—such as an IMU accelerometer (Chapter 10) or a known stereo baseline."""
        )
    )
)
