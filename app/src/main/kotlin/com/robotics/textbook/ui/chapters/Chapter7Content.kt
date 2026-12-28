package com.robotics.textbook.ui.chapters

import com.robotics.textbook.ui.components.CalloutKind
import com.robotics.textbook.ui.components.DerivationStep
import com.robotics.textbook.ui.components.NotationItem
import com.robotics.textbook.ui.components.SelfCheckQuestion
import com.robotics.textbook.ui.components.TextbookBlock
import com.robotics.textbook.ui.components.TextbookChapter

private val HOMOGRAPHY_SVG = """
<svg viewBox="0 0 360 165" xmlns="http://www.w3.org/2000/svg">
  <rect x="0" y="0" width="360" height="165" fill="#0B101B" rx="8"/>
  <!-- Left: World Plane Z=0 -->
  <g transform="translate(22,36)">
    <rect x="0" y="10" width="82" height="82" fill="rgba(56,189,248,0.10)" stroke="#38BDF8" stroke-width="1.8"/>
    <line x1="41" y1="10" x2="41" y2="92" stroke="#38BDF8" stroke-width="1" stroke-dasharray="3,3"/>
    <line x1="0" y1="51" x2="82" y2="51" stroke="#38BDF8" stroke-width="1" stroke-dasharray="3,3"/>
    <circle cx="0" cy="10" r="3.5" fill="#FBBF24"/>
    <circle cx="82" cy="10" r="3.5" fill="#FBBF24"/>
    <circle cx="82" cy="92" r="3.5" fill="#FBBF24"/>
    <circle cx="0" cy="92" r="3.5" fill="#FBBF24"/>
    <text x="6" y="112" fill="#38BDF8" font-size="10.5" font-family="monospace">World Plane (Z=0)</text>
  </g>
  <!-- Mapping Arrow H -->
  <line x1="114" y1="84" x2="176" y2="84" stroke="#FBBF24" stroke-width="2"/>
  <polygon points="176,84 168,79 168,89" fill="#FBBF24"/>
  <text x="122" y="75" fill="#FBBF24" font-size="11.5" font-family="monospace">ũ' ~ H ũ</text>
  <text x="120" y="100" fill="#94A3B8" font-size="9.5" font-family="monospace">8 DOF (PGL 3)</text>
  <!-- Right: Perspective Quad + Vanishing Point + Horizon -->
  <line x1="190" y1="24.3" x2="346" y2="24.3" stroke="#F43F5E" stroke-width="1.3" stroke-dasharray="5,4"/>
  <text x="200" y="17" fill="#F43F5E" font-size="10" font-family="monospace">Vanishing line l_∞</text>
  <!-- Rays converging to exact vanishing point v1 = (291.4, 24.3) -->
  <line x1="205" y1="128" x2="291.4" y2="24.3" stroke="#64748B" stroke-width="1" stroke-dasharray="3,3"/>
  <line x1="322" y1="138" x2="291.4" y2="24.3" stroke="#64748B" stroke-width="1" stroke-dasharray="3,3"/>
  <circle cx="291.4" cy="24.3" r="4" fill="#F43F5E"/>
  <text x="299" y="34" fill="#F43F5E" font-size="10" font-family="monospace">v₁</text>
  <!-- Warped quad -->
  <polygon points="240,86 308,86 322,138 205,128" fill="rgba(251,191,36,0.12)" stroke="#FBBF24" stroke-width="2"/>
  <circle cx="240" cy="86" r="3.5" fill="#FBBF24"/>
  <circle cx="308" cy="86" r="3.5" fill="#FBBF24"/>
  <circle cx="322" cy="138" r="3.5" fill="#FBBF24"/>
  <circle cx="205" cy="128" r="3.5" fill="#FBBF24"/>
  <text x="218" y="155" fill="#FBBF24" font-size="10.5" font-family="monospace">Image Plane P²</text>
</svg>
""".trimIndent()

private val CROSS_RATIO_SVG = """
<svg viewBox="0 0 360 124" xmlns="http://www.w3.org/2000/svg">
  <rect x="0" y="0" width="360" height="124" fill="#0B101B" rx="8"/>
  <!-- Camera center O -->
  <circle cx="48" cy="20" r="4" fill="#F8FAFC"/>
  <text x="56" y="23" fill="#F8FAFC" font-size="10" font-family="monospace">O (Projection Center)</text>
  <!-- Four rays through A(100,95), B(155,95), C(215,95), D(300,95) extended to y=102 -->
  <line x1="48" y1="20" x2="104.9" y2="102" stroke="#38BDF8" stroke-width="1.2" opacity="0.65"/>
  <line x1="48" y1="20" x2="165.0" y2="102" stroke="#38BDF8" stroke-width="1.2" opacity="0.65"/>
  <line x1="48" y1="20" x2="230.6" y2="102" stroke="#38BDF8" stroke-width="1.2" opacity="0.65"/>
  <line x1="48" y1="20" x2="323.5" y2="102" stroke="#38BDF8" stroke-width="1.2" opacity="0.65"/>
  <!-- Line 1 (tilted: y = 75.8 - 0.1*x) with exact analytical ray intersections A', B', C', D' -->
  <line x1="70" y1="68.8" x2="210" y2="54.8" stroke="#22D3EE" stroke-width="1.8"/>
  <circle cx="81.1" cy="67.7" r="3.3" fill="#22D3EE"/>
  <circle cx="111.7" cy="64.6" r="3.3" fill="#22D3EE"/>
  <circle cx="140.9" cy="61.7" r="3.3" fill="#22D3EE"/>
  <circle cx="176.3" cy="58.2" r="3.3" fill="#22D3EE"/>
  <text x="182" y="48" fill="#22D3EE" font-size="9.5" font-family="monospace">A', B', C', D'</text>
  <!-- Line 2 (horizontal, y = 95) -->
  <line x1="90" y1="95" x2="335" y2="95" stroke="#FBBF24" stroke-width="1.8"/>
  <circle cx="100" cy="95" r="3.5" fill="#FBBF24"/>
  <circle cx="155" cy="95" r="3.5" fill="#FBBF24"/>
  <circle cx="215" cy="95" r="3.5" fill="#FBBF24"/>
  <circle cx="300" cy="95" r="3.5" fill="#FBBF24"/>
  <text x="96" y="111" fill="#FBBF24" font-size="10" font-family="monospace">A</text>
  <text x="151" y="111" fill="#FBBF24" font-size="10" font-family="monospace">B</text>
  <text x="211" y="111" fill="#FBBF24" font-size="10" font-family="monospace">C</text>
  <text x="296" y="111" fill="#FBBF24" font-size="10" font-family="monospace">D</text>
  <text x="350" y="79" text-anchor="end" fill="#10B981" font-size="9" font-family="monospace">CR(A,B;C,D) = CR(A',B';C',D')</text>
</svg>
""".trimIndent()

val CHAPTER_7_TEXTBOOK = TextbookChapter(
    number = 7,
    title = "Planar Homographies & Normalized DLT",
    subtitle = "The geometry of the projective plane P²: how planar scenes and pure camera rotations induce 8-DOF homographies H, why Hartley normalization saves DLT from catastrophic ill-conditioning, and how K⁻¹H unlocks full 6-DOF planar AR.",
    prerequisites = "Chapter 6 (homogeneous coordinates, pinhole K, SE(3)) and linear least squares / SVD nullspaces.",
    notation = listOf(
        NotationItem("""\mathbb{P}^2""", "2D projective plane: homogeneous points \\(\\tilde{\\mathbf{x}} \\sim [x, y, 1]^\\top\\) and lines \\(\\mathbf{l} \\in \\mathbb{R}^3 \\setminus \\{\\mathbf{0}\\}\\)."),
        NotationItem("""H \in \mathrm{PGL}(3)""", "Invertible \\(3\\times 3\\) **homography matrix** defined up to non-zero scale (8 degrees of freedom)."),
        NotationItem("""\mathbf{v},\; \mathbf{l}_\infty""", "Vanishing point (\\(\\mathbf{l}_1 \\times \\mathbf{l}_2\\)) and vanishing / horizon line (\\(\\mathbf{v}_1 \\times \\mathbf{v}_2\\))."),
        NotationItem("""\mathrm{CR}(A,B;C,D)""", "Projective **cross-ratio** of 4 collinear points—strictly invariant under any homography \\(H\\)."),
        NotationItem("""T_{\text{src}},\; T_{\text{dst}}""", "Hartley isotropic similarity transforms centering points at \\((0,0)\\) with mean radius \\(\\sqrt{2}\\)."),
        NotationItem("""\kappa_{\text{eff}}(A)""", "Effective singular-value condition number \\(\\sigma_1 / \\sigma_8\\) of the DLT linear system.")
    ),
    blocks = listOf(
        // 7.1
        TextbookBlock.Heading("7.1", "The Projective Plane P², Vanishing Points & Cross-Ratio"),
        TextbookBlock.Prose(
            """In Euclidean geometry, parallel lines never meet—a constant nuisance in algebra full of special cases. In the **projective plane \(\mathbb{P}^2\)**, points and lines are completely dual \(3\)-vectors defined up to non-zero scale:
• A point \(\tilde{\mathbf{x}}\) lies on line \(\mathbf{l}\) if and only if \(\mathbf{l}^\top \tilde{\mathbf{x}} = 0\).
• The line joining two points is their cross product: \(\mathbf{l} = \tilde{\mathbf{x}}_1 \times \tilde{\mathbf{x}}_2\).
• The intersection of **any** two distinct lines is also their cross product: \(\tilde{\mathbf{v}} = \mathbf{l}_1 \times \mathbf{l}_2\)!

If two lines are parallel in Euclidean 2D, their intersection simply has third coordinate \(w = 0\): an **ideal point at infinity** \([d_x, d_y, 0]^\top\). Under perspective projection, a planar homography \(H \in \mathrm{PGL}(3)\) maps those points at infinity to finite **vanishing points** \(\mathbf{v}\) inside the image, and maps the line at infinity to the finite **horizon / vanishing line** \(\mathbf{l}_\infty = \mathbf{v}_1 \times \mathbf{v}_2\)!"""
        ),
        TextbookBlock.Diagram(
            svg = HOMOGRAPHY_SVG,
            caption = "A planar homography H maps a world rectangle onto a perspective quadrilateral in P², sending parallel edges to intersect at finite vanishing points on l_∞."
        ),
        TextbookBlock.Prose(
            """Perspective projection destroys lengths, angles, parallelism, and even simple ratios of lengths (a midpoint on a tilted road is *not* the midpoint in pixels!). Yet one remarkable scalar survives every possible projective warp untouched—the **Cross-Ratio** of four collinear points:"""
        ),
        TextbookBlock.Diagram(
            svg = CROSS_RATIO_SVG,
            caption = "No matter how steeply you slice a pencil of 4 rays from O, the ratio of ratios CR(A,B;C,D) stays strictly constant."
        ),
        TextbookBlock.Equation(
            latex = """\mathrm{CR}(A, B; C, D) \triangleq \frac{|AC|\cdot|BD|}{|AD|\cdot|BC|} = \mathrm{CR}(H(A), H(B); H(C), H(D))""",
            caption = "The fundamental 1D projective invariant: preserved exactly by every 3×3 homography H."
        ),

        // 7.2
        TextbookBlock.Heading("7.2", "Two Physical Situations Where Homographies Arise in Robotics"),
        TextbookBlock.Prose(
            """A general 3D scene with varying depths *cannot* be warped between two camera views by a single \(3\times 3\) homography—parallax depends on depth \(Z\) (Chapter 9). However, in **two extraordinarily common robotics scenarios**, the mapping is an **exact** homography \(\tilde{\mathbf{u}}' \sim H \tilde{\mathbf{u}}\):
• **Case 1 — Planar Scene (\(Z_W = 0\)):** Viewing a floor, wall, road surface, checkerboard, AprilTag, or book cover from any 6-DOF pose \(T_{CW} \in SE(3)\).
• **Case 2 — Pure Camera Rotation (\(\mathbf{t} = \mathbf{0}\)):** Panning/tilting a camera about its optical center (panorama stitching, gimbal cameras, or scenes at infinity), regardless of 3D depth!"""
        ),
        TextbookBlock.Equation(
            latex = """H_{\text{plane}} \sim K \begin{bmatrix} \mathbf{r}_1 & \mathbf{r}_2 & \mathbf{t}_{CW} \end{bmatrix}, \qquad H_{\text{rot}} \sim K\,R_{21}\,K^{-1}""",
            caption = """Left: world-plane-to-image homography (\(Z_W = 0\) drops column \(\mathbf{r}_3\)). Right: pure-rotation homography between two views (conjugate to \(R_{21}\) in \(\mathrm{PGL}(3)\))."""
        ),
        TextbookBlock.Derivation(
            title = """Deriving Both \(H_{\text{plane}}\) and \(H_{\text{rot}}\) from the Pinhole Equation""",
            steps = listOf(
                DerivationStep(
                    prose = """**Case 1 (Planar Scene):** Set \(Z_W = 0\) in the pinhole projection equation \(\lambda\tilde{\mathbf{u}} = K[R_{CW}\mid\mathbf{t}_{CW}][X_W, Y_W, Z_W, 1]^\top\). The third rotation column \(\mathbf{r}_3\) multiplies zero and disappears:""",
                    equationLatex = """\lambda\begin{bmatrix} u \\ v \\ 1 \end{bmatrix} = K \begin{bmatrix} \mathbf{r}_1 & \mathbf{r}_2 & \mathbf{r}_3 & \mathbf{t}_{CW} \end{bmatrix} \begin{bmatrix} X_W \\ Y_W \\ 0 \\ 1 \end{bmatrix} = \underbrace{K \begin{bmatrix} \mathbf{r}_1 & \mathbf{r}_2 & \mathbf{t}_{CW} \end{bmatrix}}_{H_{\text{plane}}} \begin{bmatrix} X_W \\ Y_W \\ 1 \end{bmatrix}"""
                ),
                DerivationStep(
                    prose = """**Case 2 (Pure Rotation):** When camera 2 shares the same optical center as camera 1 (\(\mathbf{t}_{21} = \mathbf{0}\)), every 3D point satisfies \(\mathbf{P}_2 = R_{21}\mathbf{P}_1\). Since \(\mathbf{P}_1 = \lambda_1 K^{-1}\tilde{\mathbf{u}}_1\) and \(\lambda_2\tilde{\mathbf{u}}_2 = K\mathbf{P}_2\):""",
                    equationLatex = """\lambda_2\tilde{\mathbf{u}}_2 = K R_{21} (\lambda_1 K^{-1}\tilde{\mathbf{u}}_1) \implies \tilde{\mathbf{u}}_2 \sim \left(K R_{21} K^{-1}\right)\tilde{\mathbf{u}}_1"""
                ),
                DerivationStep(
                    prose = """Notice that **depth \(\lambda_1\) cancels out completely** in pure rotation—which is why rotating a phone in place stitches seamless panoramas, yet reveals **zero 3D depth** (no baseline parallax!)."""
                )
            )
        ),

        // 7.3
        TextbookBlock.Heading("7.3", "Direct Linear Transform (DLT) & Hartley Normalization"),
        TextbookBlock.Prose(
            """Because \(H\) is a \(3\times 3\) matrix defined up to scale, it has \(9 - 1 = \mathbf{8}\) degrees of freedom. Each point correspondence \(\tilde{\mathbf{x}}_i \leftrightarrow \tilde{\mathbf{x}}_i'\) supplies **2 independent linear equations**, so **4 point pairs** (no 3 collinear) determine \(H\) uniquely!

Using the cross-product trick \(\tilde{\mathbf{x}}_i' \times (H\tilde{\mathbf{x}}_i) = \mathbf{0}\) eliminates the unknown projective depth \(\lambda_i\) cleanly and yields a homogeneous linear system \(A\mathbf{h} = \mathbf{0}\) where \(\mathbf{h} \in \mathbb{R}^9\) stacks the rows of \(H\):"""
        ),
        TextbookBlock.Equation(
            latex = """\begin{bmatrix} -x_i & -y_i & -1 & 0 & 0 & 0 & x_i' x_i & x_i' y_i & x_i' \\ 0 & 0 & 0 & -x_i & -y_i & -1 & y_i' x_i & y_i' y_i & y_i' \end{bmatrix} \mathbf{h} = \mathbf{0}""",
            caption = """Two DLT rows per correspondence. Stacking \(N \ge 4\) pairs gives \(A \in \mathbb{R}^{2N\times 9}\); the unit right singular vector of \(A\) with smallest singular value minimizes \(\|A\mathbf{h}\|^2\)."""
        ),
        TextbookBlock.Callout(
            kind = CalloutKind.HARDWARE,
            title = "Why Raw DLT Fails Without Hartley (1997) Normalization",
            body = """Look at the entries inside one DLT row when coordinates are raw image pixels (\(x' \approx 1000\)): the matrix mixes \(O(1)\) entries (`-1`) with \(O(10^6)\) entries (`x'x`)! That forces raw DLT to have massive condition numbers, making it hyper-sensitive to 1-pixel corner jitter.

**Hartley Isotropic Normalization** (Hartley 1997; Hartley & Zisserman 2004, Ch. 4) translates each point set to mean \((0,0)\) and scales it to mean radius \(\sqrt{2}\) via \(T_{\text{src}}, T_{\text{dst}}\), solves \(\tilde{A}\tilde{\mathbf{h}} = \mathbf{0}\) via direct thin SVD in clean \(O(1)\) coordinates, and transforms back: \(H = T_{\text{dst}}^{-1}\tilde{H}T_{\text{src}}\). Condition number drops by **4–5 orders of magnitude** instantly!"""
        ),
        TextbookBlock.LabCheckpoint(
            title = "Drag 4 Corners, Watch Vanishing Lines, Cross-Ratio & Hartley Conditioning",
            prompt = """Open the **Sandbox** tab! Drag any of the 4 glowing quad corners into steep perspective:
• Watch opposite edges converge at **vanishing points \(v_1, v_2\)** defining the dashed red **horizon line \(\mathbf{l}_\infty\)**.
• Check the **Cross-Ratio meter**: the Euclidean length ratio `|AB|/|BC|` swings wildly, while `CR(A,B;C,D)` stays locked at `1.5000`!
• Compare **Raw DLT \(\kappa\)** vs. **Hartley Normalized \(\kappa\)**, and toggle **AR 3D Cube**!""",
            buttonLabel = "Launch Projective Sandbox",
            targetLabKey = "sandbox"
        ),

        // 7.4
        TextbookBlock.Heading("7.4", """Recovering 6-DOF Pose \(T_{CW} \in SE(3)\) from a Calibrated Homography"""),
        TextbookBlock.Prose(
            """Here is where Track 1's Lie theory (\(SO(3)\)) and Track 2's projective geometry click together! Suppose we know our camera's intrinsic matrix \(K\) (from Chapter 6) and compute the planar homography \(H_{\text{plane}}\) mapping a flat rectangle of known aspect ratio on \(Z_W = 0\) into the image (so its inverse \(H_{\text{rect}} = H_{\text{plane}}^{-1}\) rectifies oblique photo pixels back to the fronto-parallel plane). Can we recover the **full 6-DOF 3D pose** \(T_{CW} = [R_{CW}\mid\mathbf{t}_{CW}] \in SE(3)\)? Yes—in closed form!"""
        ),
        TextbookBlock.Equation(
            latex = """M \triangleq K^{-1} H = \lambda \begin{bmatrix} \mathbf{r}_1 & \mathbf{r}_2 & \mathbf{t}_{CW} \end{bmatrix}, \qquad \lambda = \frac{\|\mathbf{m}_1\| + \|\mathbf{m}_2\|}{2}, \qquad \mathbf{r}_3 = \mathbf{r}_1 \times \mathbf{r}_2""",
            caption = "Decomposing a calibrated planar homography directly into 3D rotation and translation, followed by Markley's SO(3) SVD projection!"
        ),
        TextbookBlock.Derivation(
            title = "Exact Planar Pose Decomposition & Cheirality Sign Fix",
            steps = listOf(
                DerivationStep(
                    prose = """Since \(H = \lambda K[\mathbf{r}_1,\; \mathbf{r}_2,\; \mathbf{t}_{CW}]\) for some unknown non-zero scale \(\lambda\), left-multiplying by \(K^{-1}\) isolates the extrinsics up to \(\lambda\):""",
                    equationLatex = """K^{-1}H = \begin{bmatrix} \mathbf{m}_1 & \mathbf{m}_2 & \mathbf{m}_3 \end{bmatrix} = \lambda \begin{bmatrix} \mathbf{r}_1 & \mathbf{r}_2 & \mathbf{t}_{CW} \end{bmatrix}"""
                ),
                DerivationStep(
                    prose = """Because columns of \(R_{CW} \in SO(3)\) are unit vectors (\(\|\mathbf{r}_1\| = \|\mathbf{r}_2\| = 1\)), the magnitude of \(\lambda\) is directly observable as \(|\lambda| = \frac{1}{2}(\|\mathbf{m}_1\| + \|\mathbf{m}_2\|)\). The sign of \(\lambda\) is fixed by **cheirality** (the physical object lies *in front* of the camera, so \(t_z = m_{3,z}/\lambda > 0\))."""
                ),
                DerivationStep(
                    prose = """Divide by \(\lambda\) to obtain \(\mathbf{r}_1, \mathbf{r}_2, \mathbf{t}_{CW}\), form \(\mathbf{r}_3 = \mathbf{r}_1 \times \mathbf{r}_2\), and—because noisy pixel corners slightly break orthogonality \(\mathbf{r}_1^\top \mathbf{r}_2 = 0\)—project \([\mathbf{r}_1, \mathbf{r}_2, \mathbf{r}_3]\) onto the **nearest exact proper rotation on \(SO(3)\)** using our Chapter 4 Markley SVD projection!"""
                )
            )
        ),
        TextbookBlock.Callout(
            kind = CalloutKind.KEY_TAKEAWAY,
            title = "Foreshadowing Chapter 8 (Zhang's Camera Calibration)",
            body = """Notice the two hidden geometric constraints inside \(K^{-1}H = \lambda[\mathbf{r}_1, \mathbf{r}_2, \mathbf{t}]\): \(\mathbf{r}_1^\top \mathbf{r}_2 = 0\) and \(\|\mathbf{r}_1\| = \|\mathbf{r}_2\|\). When \(K\) is **unknown**, those exact two constraints turn every observed homography \(H\) into 2 linear equations on the **Image of the Absolute Conic** \(\omega = K^{-\top}K^{-1}\)—which is the entire genius of Zhang's calibration method in Chapter 8!"""
        ),
        TextbookBlock.LabCheckpoint(
            title = "Scan a Tilted Book & Drop a 3D AR Cube Onto It with Camera2",
            prompt = """Open the **Rectify & AR** tab! Point your phone at **any angled flat rectangle** (a book, sheet of A4 paper, laptop screen, or coaster), tap **Freeze Frame for 4-Corner Homography**, and drag the 4 handles onto its corners:
• View **AR 3D Cube**: see a 3D wireframe cube + RGB XYZ triad stand straight out of the physical book using your phone's real \(K\) and \(K^{-1}H_{\text{plane}} \to SE(3)\)!
• Switch to **Rectified Scan**: watch backward bilinear sampling \(\tilde{\mathbf{u}}_{\text{src}} \sim H_{\text{rect}}^{-1}\tilde{\mathbf{u}}_{\text{dst}} = H_{\text{plane}}\tilde{\mathbf{u}}_{\text{dst}}\) flatten your oblique photo into a fronto-parallel top-down scan!""",
            buttonLabel = "Launch Rectify & AR Camera Lab",
            targetLabKey = "rectify_ar"
        )
    ),
    selfChecks = listOf(
        SelfCheckQuestion(
            question = """Why does a planar homography \(H \in \mathbb{R}^{3\times 3}\) have only **8** degrees of freedom instead of 9, and why do 4 point pairs fail if 3 of them are collinear?""",
            answer = """Because homogeneous coordinates are equivalent under any non-zero scalar multiple (\(\lambda H\) produces the exact same pixel mapping as \(H\)), removing 1 DOF (\(9 - 1 = 8\)). If 3 of the 4 points lie on a single line, those 3 points constrain only that 1D line and leave the homography under-determined (rank of \(A\) drops below 8), so no unique solution exists."""
        ),
        SelfCheckQuestion(
            question = """When rectifying a photo via \(H_{\text{rect}} = H_{\text{plane}}^{-1}\) into a bird's-eye bitmap, why do we loop over **destination** pixels and map backward with \(\tilde{\mathbf{u}}_{\text{src}} \sim H_{\text{rect}}^{-1}\tilde{\mathbf{u}}_{\text{dst}} = H_{\text{plane}}\tilde{\mathbf{u}}_{\text{dst}}\), instead of splatting forward from source pixels?""",
            answer = """Forward splatting leaves ugly black **holes** (cracks) wherever the image stretches under perspective (nearby pixels in the source map multiple pixels apart in the destination) and requires messy irregular interpolation. Backward (inverse) mapping guarantees **every single destination pixel** samples a clean bilinear interpolation of its exact 4 neighboring source pixels!"""
        ),
        SelfCheckQuestion(
            question = """Why does `decomposePlanarPose(H, K)` know the exact 3D direction of the camera translation \(\mathbf{t}_{CW}\), yet only recovers the metric distance in units of the rectangle's chosen width?""",
            answer = """Scaling the physical plane coordinates \((X_W, Y_W)\) by \(s\) scales the first two columns of \(H\) by \(1/s\) without touching the third column \(\mathbf{t}_{CW}\), which scales \(\lambda \to \lambda/s\) and therefore scales \(\mathbf{t}_{CW} \to s\,\mathbf{t}_{CW}\)! Knowing the real-world width of the book or checkerboard square (say \(21\text{ cm}\) for A4 paper) immediately pins down exact metric depth in meters."""
        )
    )
)
