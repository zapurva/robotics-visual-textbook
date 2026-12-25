package com.robotics.textbook.ui.chapters

import com.robotics.textbook.ui.components.CalloutKind
import com.robotics.textbook.ui.components.DerivationStep
import com.robotics.textbook.ui.components.NotationItem
import com.robotics.textbook.ui.components.SelfCheckQuestion
import com.robotics.textbook.ui.components.TextbookBlock
import com.robotics.textbook.ui.components.TextbookChapter

val CHAPTER_4_TEXTBOOK = TextbookChapter(
    number = 4,
    title = "Static Attitude Determination",
    subtitle = "Computing full 3D orientation instantaneously from vector observations alone—from degree-of-freedom counting and Black's TRIAD algorithm to Grace Wahba's classic optimization problem and Markley's SVD solution.",
    prerequisites = "Chapters 1–3 (ENU vs. body frames, SO(3), specific force, geomagnetic dip angle) plus trace and Singular Value Decomposition (SVD).",
    notation = listOf(
        NotationItem("""\hat{\mathbf{r}}_a,\; \hat{\mathbf{r}}_m(I)""", "Known unit reference vectors in World ENU \\(\\{W\\}\\): upward specific force \\([0,0,1]^\\top\\) and magnetic field \\([0, \\cos I, -\\sin I]^\\top\\)."),
        NotationItem("""\hat{\mathbf{b}}_a,\; \hat{\mathbf{b}}_m""", "Normalized instantaneous accelerometer and magnetometer readings in Body \\(\\{B\\}\\)."),
        NotationItem("""I""", "Local geomagnetic **inclination (dip) angle**: \\(\\sin I = -\\hat{\\mathbf{b}}_a^\\top \\hat{\\mathbf{b}}_m\\)."),
        NotationItem("""T_W,\; T_B \in SO(3)""", "Orthonormal triad basis matrices constructed from two non-collinear vectors."),
        NotationItem("""L(R_{WB})""", "**Wahba's weighted loss** measuring squared alignment error across \\(n \\ge 2\\) vector pairs."),
        NotationItem("""B = \sum_i w_i \hat{\mathbf{r}}_i \hat{\mathbf{b}}_i^\top""", "**Attitude profile matrix** whose SVD yields the globally optimal rotation \\(R_{WB}^* \\in SO(3)\\).")
    ),
    blocks = listOf(
        // 4.1
        TextbookBlock.Heading("4.1", "Counting Degrees of Freedom: Why Two Non-Collinear Vectors Suffice"),
        TextbookBlock.Prose(
            """In Chapters 2 and 3 we integrated gyroscope rates over time—an inherently *dead-reckoning* process that forgets its starting point and drifts forever. Now we ask the opposite question: **can we determine full 3D orientation \(R_{WB} \in SO(3)\) from a single instant in time, with zero memory and zero integration?**

Let us count degrees of freedom carefully:
• **One unit vector** (say, gravity \(\hat{\mathbf{b}}_a = R_{WB}^\top \hat{\mathbf{r}}_a\)) provides **2 scalar constraints** (latitude and longitude on the unit sphere \(S^2\)). That fixes pitch and roll, leaving **1 unobservable DOF**: spinning around the vertical axis leaves \(\hat{\mathbf{b}}_a\) untouched.
• **A second, non-collinear unit vector** (Earth's magnetic field \(\hat{\mathbf{b}}_m = R_{WB}^\top \hat{\mathbf{r}}_m\)) adds 2 more constraints, for a total of **4 scalar equations** for the **3 DOF** of \(SO(3)\)!"""
        ),
        TextbookBlock.Equation(
            latex = """\hat{\mathbf{b}}_a^\top \hat{\mathbf{b}}_m = \left(R_{WB}^\top \hat{\mathbf{r}}_a\right)^\top \left(R_{WB}^\top \hat{\mathbf{r}}_m\right) = \hat{\mathbf{r}}_a^\top \hat{\mathbf{r}}_m = -\sin I""",
            caption = "Because rotations preserve inner products, the angle between gravity and Earth's magnetic field is a rotation-invariant compatibility check!"
        ),
        TextbookBlock.Callout(
            kind = CalloutKind.INTUITION,
            title = "What Happens to That 1 Redundant Constraint in the Real World?",
            body = """If our sensors were noiseless and undisturbed, the measured angle between \(\hat{\mathbf{b}}_a\) and \(\hat{\mathbf{b}}_m\) would always equal \(90^\circ + I\). In reality, **linear acceleration** tilts \(\hat{\mathbf{b}}_a\) and **nearby metal/magnets** bend \(\hat{\mathbf{b}}_m\), causing the two measured vectors to disagree on the dip angle (\(\Delta I = |I_{\text{meas}} - I_{\text{ref}}| > 0\)).

The **entire philosophical difference** between TRIAD and Wahba's SVD is how they resolve that 1 redundant degree of disagreement!"""
        ),

        // 4.2
        TextbookBlock.Heading("4.2", "The TRIAD Algorithm: Algebraic Attitude with Explicit Priority"),
        TextbookBlock.Prose(
            """Invented by Harold Black in 1964 for early spacecraft attitude determination (using a sun sensor and a magnetometer), **TRIAD** resolves the over-determined angle discrepancy asymmetrically: you designate one vector as the **primary (anchor) measurement** \(\hat{\mathbf{v}}_1\) and trust it **100%**, using the secondary vector \(\hat{\mathbf{v}}_2\) *solely* to resolve the remaining 1-DOF rotation around \(\hat{\mathbf{v}}_1\).

Using Gram–Schmidt via cross products, we build an identical right-handed orthonormal triad in both frames \(\{B\}\) and \(\{W\}\):"""
        ),
        TextbookBlock.Equation(
            latex = """\mathbf{t}_1 = \hat{\mathbf{v}}_1, \qquad \mathbf{t}_2 = \frac{\hat{\mathbf{v}}_1 \times \hat{\mathbf{v}}_2}{\|\hat{\mathbf{v}}_1 \times \hat{\mathbf{v}}_2\|}, \qquad \mathbf{t}_3 = \mathbf{t}_1 \times \mathbf{t}_2, \qquad R_{\text{TRIAD}} = T_W T_B^\top""",
            caption = """TRIAD constructs right-handed frames \(T_W = [\mathbf{t}_{1,W}, \mathbf{t}_{2,W}, \mathbf{t}_{3,W}]\) and \(T_B = [\mathbf{t}_{1,B}, \mathbf{t}_{2,B}, \mathbf{t}_{3,B}]\) and maps one directly onto the other."""
        ),
        TextbookBlock.Diagram(
            svg = """
                <svg viewBox="0 0 600 240" xmlns="http://www.w3.org/2000/svg" font-family="-apple-system, Roboto, sans-serif">
                  <defs>
                    <marker id="c4-aa" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="6" markerHeight="6" orient="auto-start-reverse"><path d="M 0 1 L 10 5 L 0 9 z" fill="#FBBF24"/></marker>
                    <marker id="c4-am" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="6" markerHeight="6" orient="auto-start-reverse"><path d="M 0 1 L 10 5 L 0 9 z" fill="#C084FC"/></marker>
                    <marker id="c4-ax" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="6" markerHeight="6" orient="auto-start-reverse"><path d="M 0 1 L 10 5 L 0 9 z" fill="#F43F5E"/></marker>
                    <marker id="c4-ay" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="6" markerHeight="6" orient="auto-start-reverse"><path d="M 0 1 L 10 5 L 0 9 z" fill="#22C55E"/></marker>
                    <marker id="c4-az" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="6" markerHeight="6" orient="auto-start-reverse"><path d="M 0 1 L 10 5 L 0 9 z" fill="#38BDF8"/></marker>
                  </defs>
                  <rect x="0" y="0" width="600" height="240" rx="10" fill="#0B101B"/>
                  <!-- Panel 1: Geomagnetic Dip Angle I in ENU -->
                  <rect x="10" y="10" width="275" height="220" rx="8" fill="#131B2E" stroke="#283550"/>
                  <text x="22" y="29" fill="#C084FC" font-size="11" font-weight="700" letter-spacing="0.8">WORLD ENU &amp; DIP ANGLE I</text>
                  <!-- Horizon line -->
                  <line x1="34" y1="132" x2="262" y2="132" stroke="#475569" stroke-width="1.3" stroke-dasharray="4 3"/>
                  <text x="224" y="125" fill="#22C55E" font-size="10.5" font-weight="700">+N (+Y)</text>
                  <!-- Gravity specific force +Z -->
                  <line x1="108" y1="132" x2="108" y2="54" stroke="#FBBF24" stroke-width="2.6" marker-end="url(#c4-aa)"/>
                  <text x="116" y="64" fill="#FBBF24" font-size="11" font-weight="700">r̂_a = [0, 0, 1]ᵀ</text>
                  <text x="116" y="78" fill="#94A3B8" font-size="9.5">(+Up / Specific Force)</text>
                  <!-- Magnetic reference vector dipping by I -->
                  <line x1="108" y1="132" x2="210" y2="188" stroke="#C084FC" stroke-width="2.6" marker-end="url(#c4-am)"/>
                  <text x="148" y="205" fill="#C084FC" font-size="10.5" font-weight="700">r̂_m = [0, cos I, −sin I]ᵀ</text>
                  <!-- Dip angle arc -->
                  <path d="M 156 132 A 48 48 0 0 1 150 155" fill="none" stroke="#38BDF8" stroke-width="2"/>
                  <text x="163" y="150" fill="#38BDF8" font-size="11.5" font-weight="700">I</text>
                  <!-- 90+I compatibility note -->
                  <text x="22" y="220" fill="#94A3B8" font-size="10">r̂_a · r̂_m = b̂_a · b̂_m = −sin I</text>

                  <!-- Panel 2: TRIAD Gram-Schmidt Orthogonalization -->
                  <rect x="295" y="10" width="295" height="220" rx="8" fill="#131B2E" stroke="#283550"/>
                  <text x="307" y="29" fill="#38BDF8" font-size="11" font-weight="700" letter-spacing="0.8">TRIAD ORTHONORMAL BASIS</text>
                  <!-- Raw secondary vector v2 (non-orthogonal) -->
                  <line x1="418" y1="158" x2="522" y2="178" stroke="#C084FC" stroke-width="1.8" stroke-dasharray="4 3" marker-end="url(#c4-am)"/>
                  <text x="526" y="182" fill="#C084FC" font-size="10.5">v̂₂ (Mag)</text>
                  <!-- t1 = v1 (Primary Anchor) -->
                  <line x1="418" y1="158" x2="418" y2="62" stroke="#FBBF24" stroke-width="2.8" marker-end="url(#c4-aa)"/>
                  <text x="426" y="68" fill="#FBBF24" font-size="11" font-weight="700">t₁ = v̂₁ (Anchor)</text>
                  <!-- t2 = (v1 x v2) / ||...|| -->
                  <line x1="418" y1="158" x2="342" y2="188" stroke="#F43F5E" stroke-width="2.5" marker-end="url(#c4-ax)"/>
                  <text x="306" y="198" fill="#F43F5E" font-size="10.5" font-weight="700">t₂ ∝ v̂₁ × v̂₂</text>
                  <!-- t3 = t1 x t2 (horizontal projection) -->
                  <line x1="418" y1="158" x2="526" y2="130" stroke="#22C55E" stroke-width="2.5" marker-end="url(#c4-ay)"/>
                  <text x="492" y="122" fill="#22C55E" font-size="10.5" font-weight="700">t₃ = t₁ × t₂</text>
                  <!-- Right angle box between t1 and t3 -->
                  <path d="M 418 142 L 432 138 L 432 154" fill="none" stroke="#94A3B8" stroke-width="1.2"/>
                  <!-- Mapping formula -->
                  <rect x="312" y="203" width="262" height="20" rx="4" fill="#0B101B" stroke="#283550"/>
                  <text x="443" y="217" fill="#38BDF8" font-size="10.5" font-weight="700" text-anchor="middle">R_TRIAD = T_W T_Bᵀ ∈ SO(3)   (ignores dip I!)</text>
                </svg>
            """.trimIndent(),
            caption = """Left: Earth's magnetic field dips below the horizontal North axis by inclination \(I\). Right: Gravity-Primary TRIAD locks \(\mathbf{t}_1\) to gravity and projects out the dip component of \(\hat{\mathbf{v}}_2\) via cross products."""
        ),
        TextbookBlock.Derivation(
            title = """Proving \(R_{\text{TRIAD}} \in SO(3)\) and Why Gravity-Primary TRIAD Ignores Dip Angle \(I\)""",
            steps = listOf(
                DerivationStep(
                    prose = """By construction, the columns of \(T_B = [\mathbf{t}_{1,B},\, \mathbf{t}_{2,B},\, \mathbf{t}_{3,B}]\) are mutually perpendicular unit vectors with \(\mathbf{t}_{3,B} = \mathbf{t}_{1,B} \times \mathbf{t}_{2,B}\), so \(T_B \in SO(3)\), and identically \(T_W \in SO(3)\). Since \(SO(3)\) is closed under multiplication and inversion, \(R_{WB} = T_W T_B^\top \in SO(3)\) automatically."""
                ),
                DerivationStep(
                    prose = """Verify that \(R_{WB}\) aligns the primary vector \(\hat{\mathbf{v}}_1\) **exactly** (zero residual error):""",
                    equationLatex = """R_{WB}\,\mathbf{t}_{1,B} = T_W \left(T_B^\top \mathbf{t}_{1,B}\right) = T_W \begin{bmatrix} 1 \\ 0 \\ 0 \end{bmatrix} = \mathbf{t}_{1,W}"""
                ),
                DerivationStep(
                    prose = """Now plug in **Gravity-Primary** world ENU references \(\hat{\mathbf{v}}_{1,W} = [0, 0, 1]^\top\) (Up) and \(\hat{\mathbf{v}}_{2,W} = [0, \cos I, -\sin I]^\top\) (Magnetic North + dip \(I\)):""",
                    equationLatex = """\mathbf{t}_{1,W} = \begin{bmatrix} 0 \\ 0 \\ 1 \end{bmatrix}, \quad \mathbf{t}_{2,W} = \frac{\hat{\mathbf{v}}_{1,W} \times \hat{\mathbf{v}}_{2,W}}{\|\hat{\mathbf{v}}_{1,W} \times \hat{\mathbf{v}}_{2,W}\|} = \frac{[-\cos I,\; 0,\; 0]^\top}{|\cos I|} = \begin{bmatrix} -1 \\ 0 \\ 0 \end{bmatrix}, \quad \mathbf{t}_{3,W} = \begin{bmatrix} 0 \\ -1 \\ 0 \end{bmatrix}"""
                ),
                DerivationStep(
                    prose = """Look closely: \(\cos I\) and \(\sin I\) **canceled out completely**! Gravity-Primary TRIAD projects out the vertical component of the magnetometer reading and never needs to know your latitude's magnetic dip angle \(I\) (as long as you are not standing right on the magnetic poles where \(\cos I = 0\)). Consequently, bringing a magnet near your phone can swing **yaw**, but can **never corrupt roll or pitch** in Gravity-Primary TRIAD!"""
                )
            )
        ),

        // 4.3
        TextbookBlock.Heading("4.3", "Wahba's Problem & Markley's Optimal SVD Solution"),
        TextbookBlock.Prose(
            """TRIAD has two limitations: it only handles **two** vectors, and it throws away all information about the primary axis contained in the secondary sensor. In 1965, Grace Wahba posed the general optimal least-squares formulation for \(n \ge 2\) weighted vector observations:"""
        ),
        TextbookBlock.Equation(
            latex = """R_{WB}^* = \arg\min_{R \in SO(3)} L(R), \qquad L(R) \triangleq \frac{1}{2} \sum_{i=1}^{n} w_i \left\| \hat{\mathbf{r}}_i - R\,\hat{\mathbf{b}}_i \right\|^2""",
            caption = "Wahba's Problem (1965): find the proper rotation R ∈ SO(3) minimizing weighted squared residuals across any number of sensors."
        ),
        TextbookBlock.Prose(
            """Because \(R\) is constrained to the **curved manifold \(SO(3)\)**, you cannot just take a Euclidean derivative and set it to zero. Instead, Landis Markley (1988) showed that the **exact global minimum** on \(SO(3)\) is obtained in closed form from a single \(3\times 3\) Singular Value Decomposition (SVD) of the **attitude profile matrix** \(B\) (scalar italic \(B \in \mathbb{R}^{3\times 3}\), distinct from the bold magnetic field vector \(\mathbf{B}_B \in \mathbb{R}^3\)):"""
        ),
        TextbookBlock.Equation(
            latex = """B \triangleq \sum_{i=1}^{n} w_i\,\hat{\mathbf{r}}_i \hat{\mathbf{b}}_i^\top = U \Sigma V^\top \implies R_{WB}^* = U \begin{bmatrix} 1 & 0 & 0 \\ 0 & 1 & 0 \\ 0 & 0 & \det(U)\det(V) \end{bmatrix} V^\top""",
            caption = "Markley's SVD solution (also known as the Kabsch–Umeyama algorithm in 3D point-cloud registration and Track 2 vision!)."
        ),
        TextbookBlock.Derivation(
            title = "Proving Markley's SVD Formula Achieves the Global Minimum on SO(3)",
            steps = listOf(
                DerivationStep(
                    prose = """Expand the squared Euclidean norm inside Wahba's loss \(L(R)\), using \(\|R\hat{\mathbf{b}}_i\|^2 = \|\hat{\mathbf{b}}_i\|^2 = 1\) and \(\|\hat{\mathbf{r}}_i\|^2 = 1\):""",
                    equationLatex = """L(R) = \frac{1}{2}\sum_{i=1}^n w_i \left(2 - 2\,\hat{\mathbf{r}}_i^\top R\,\hat{\mathbf{b}}_i\right) = \sum_{i=1}^n w_i - \sum_{i=1}^n w_i\,\mathrm{tr}\!\left(R^\top \hat{\mathbf{r}}_i \hat{\mathbf{b}}_i^\top\right)"""
                ),
                DerivationStep(
                    prose = """By linearity of the trace, minimizing \(L(R)\) over \(SO(3)\) is **identical to maximizing** \(\mathrm{tr}(R^\top B)\) where \(B = \sum_i w_i \hat{\mathbf{r}}_i \hat{\mathbf{b}}_i^\top\). Substitute the SVD \(B = U\Sigma V^\top\) with \(\Sigma = \mathrm{diag}(\sigma_1, \sigma_2, \sigma_3)\) (\(\sigma_1 \ge \sigma_2 \ge \sigma_3 \ge 0\)):""",
                    equationLatex = """\mathrm{tr}(R^\top B) = \mathrm{tr}\!\left(R^\top U \Sigma V^\top\right) = \mathrm{tr}\!\left((U^\top R V)^\top \Sigma\right) = \mathrm{tr}(Z^\top \Sigma) = \sigma_1 Z_{11} + \sigma_2 Z_{22} + \sigma_3 Z_{33}"""
                ),
                DerivationStep(
                    prose = """Here \(Z \triangleq U^\top R V\) is an orthogonal matrix whose entries satisfy \(|Z_{kk}| \le 1\) and whose determinant is fixed by \(R \in SO(3)\): \(\det(Z) = \det(U)\det(V)\det(R) = \det(U)\det(V) \in \{+1, -1\}\)."""
                ),
                DerivationStep(
                    prose = """• If \(\det(U)\det(V) = +1\), the clear global maximum is \(Z^* = \mathrm{diag}(1, 1, +1)\), achieving \(\sigma_1 + \sigma_2 + \sigma_3\).
• If \(\det(U)\det(V) = -1\), \(Z = I\) is forbidden (it would produce a reflection \(\det R = -1\)!). The best valid matrix flips the sign of the **smallest** singular value \(\sigma_3\): \(Z^* = \mathrm{diag}(1, 1, -1)\), achieving \(\sigma_1 + \sigma_2 - \sigma_3\).

Solving \(U^\top R^* V = Z^*\) yields \(R^* = U\,\mathrm{diag}(1, 1, \det(U)\det(V))\,V^\top \in SO(3)\)!"""
                )
            )
        ),
        TextbookBlock.LabCheckpoint(
            title = "Compare TRIAD Priority vs. Wahba SVD Weights Live",
            prompt = """Open the **TRIAD vs SVD** lab, hold the phone still away from metal, and tap **Capture Dip \(I_{\text{ref}}\)** to lock in your location's true magnetic inclination. Now bring a laptop or magnet close to the phone (watch **Dip Residual \(\Delta I\)** turn red!):
• Compare **Gravity-Primary TRIAD** (roll/pitch stays rock solid!) against **Mag-Primary TRIAD** (entire phone tilts crazily!).
• Drag the **Wahba Weight Slider (\(w_a\) vs \(w_m\))** from \(99\%\) down to \(1\%\) and watch Wahba SVD smoothly interpolate between the two TRIAD extremes while always maintaining the lowest Wahba loss \(L(R)\)!""",
            buttonLabel = "Launch TRIAD vs SVD Lab",
            targetLabKey = "triad_svd"
        ),

        // 4.4
        TextbookBlock.Heading("4.4", "Why Static Attitude Is Not Enough: Setting Up Chapter 5"),
        TextbookBlock.Prose(
            """At this point in the textbook, you have built **two completely independent** attitude estimators from scratch:
• **Gyroscope Integration (Chapter 2):** \(R_{k+1} = R_k \mathrm{Exp}(\boldsymbol{\omega}_k \Delta t)\). Immune to shakes, linear accelerations, and magnets—silky smooth at high frequencies—but suffers unbounded **low-frequency drift** from bias and Angle Random Walk.
• **Static Attitude Determination (Chapter 4):** \(R_{\text{Wahba}}(\mathbf{f}_B, \mathbf{B}_B)\). Zero drift even after 10 hours—anchored to physical truth at low frequencies—but suffers severe **high-frequency corruption** whenever you accelerate the phone (\(\mathbf{a}_W \neq \mathbf{0}\)) or walk past ferromagnetic metal!"""
        ),
        TextbookBlock.Callout(
            kind = CalloutKind.KEY_TAKEAWAY,
            title = "Complementary Frequency Spectra → Sensor Fusion (Chapter 5)",
            body = """Notice that the gyroscope and the static accel/mag solvers have **exact opposite strengths and weaknesses** in the frequency domain. Fusing them—trusting the gyroscope over short timescales while gently pulling drift back toward gravity & magnetic north over long timescales—is the entire idea behind **Complementary Filters on \(SO(3)\)** and the **Error-State Extended Kalman Filter (ES-EKF)** in Chapter 5!"""
        ),
        TextbookBlock.LabCheckpoint(
            title = "Experience Static Jitter vs. Gyro Smoothness Firsthand",
            prompt = """Open the **Static vs Gyro** lab and tap **Sync Gyro to Static**. First shake the phone briskly side-to-side or walk near a laptop: watch the **Static Wahba** rig jitter wildly as `|‖f‖ − g|` or `ΔI` spikes, while the **Pure Gyro** rig stays razor-smooth! Then set the phone still and notice how static attitude never drifts while pure gyro slowly wanders.""",
            buttonLabel = "Launch Static vs Gyro Lab",
            targetLabKey = "static_vs_gyro"
        )
    ),
    selfChecks = listOf(
        SelfCheckQuestion(
            question = """Why does Gravity-Primary TRIAD fail completely if you stand directly on the Earth's North Magnetic Pole (where magnetic inclination \(I = +90^\circ\))?""",
            answer = """At the magnetic pole, Earth's magnetic field points straight downward (\(\hat{\mathbf{r}}_m = [0, 0, -1]^\top\)), making it **collinear** with gravity \(\hat{\mathbf{r}}_a = [0, 0, +1]^\top\)! Then \(\hat{\mathbf{r}}_a \times \hat{\mathbf{r}}_m = \mathbf{0}\) (so \(\mathbf{t}_2\) divides by zero) and the attitude profile matrix \(B\) drops to **rank 1**—neither TRIAD nor Wahba SVD can observe heading because both vectors point along the same vertical line!"""
        ),
        SelfCheckQuestion(
            question = """In Markley's SVD solution \(R^* = U\,\mathrm{diag}(1,1,\det U\det V)\,V^\top\), what happens if you forget the \(\det(U)\det(V)\) sign check and just write \(R = U V^\top\)?""",
            answer = """For 2-vector Wahba (accel + mag), \(B = w_a\hat{\mathbf{r}}_a\hat{\mathbf{b}}_a^\top + w_m\hat{\mathbf{r}}_m\hat{\mathbf{b}}_m^\top\) is the sum of two rank-1 outer products, so \(\operatorname{rank}(B) \le 2\) and \(\det(B) = 0\) identically (\(\sigma_3 = 0\))! Because the third singular vector lies in the nullspace of \(B\), an SVD solver can return it with either sign—making \(\det(UV^\top) = -1\) (a **mirror reflection** that turns the phone inside-out!) even on completely noiseless 2-vector data (and likewise whenever \(\det(B) < 0\) for \(n \ge 3\) noisy vectors). Multiplying by \(\mathrm{diag}(1,1,\det(U)\det(V))\) forces \(\det(R^*) = +1\) on \(SO(3)\)."""
        ),
        SelfCheckQuestion(
            question = """If you have 2 vector observations (accel and mag) with weight \(w_a \gg w_m\) (say \(w_a = 0.999, w_m = 0.001\)), what algorithm does Wahba's SVD converge to?""",
            answer = """It converges directly to **Gravity-Primary TRIAD**! Placing almost all weight on gravity forces \(R^*\) to align \(\hat{\mathbf{b}}_a\) with \(\hat{\mathbf{r}}_a\) almost exactly, leaving the tiny weight \(w_m\) to resolve only the free 1-DOF rotation around the vertical axis—exactly what TRIAD does algebraically."""
        )
    )
)
