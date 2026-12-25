package com.robotics.textbook.ui.chapters

import com.robotics.textbook.ui.components.CalloutKind
import com.robotics.textbook.ui.components.DerivationStep
import com.robotics.textbook.ui.components.NotationItem
import com.robotics.textbook.ui.components.SelfCheckQuestion
import com.robotics.textbook.ui.components.TextbookBlock
import com.robotics.textbook.ui.components.TextbookChapter

val CHAPTER_2_TEXTBOOK = TextbookChapter(
    number = 2,
    title = "Rotations & the SO(3) Manifold",
    subtitle = "Why 3D orientations live on a curved Lie group rather than flat Euclidean space—from first-principles kinematics and gimbal lock to Rodrigues' formula, the π-ball topology, right Jacobians, and BCH coning error.",
    prerequisites = """Chapter 1 (body vs. world frames, angular velocity \(\boldsymbol{\omega}_B\)) plus matrix multiplication and Taylor series.""",
    notation = listOf(
        NotationItem("""SO(3)""", "Special Orthogonal Group: \\(\\{R \\in \\mathbb{R}^{3\\times 3} \\mid R^\\top R = I,\\; \\det R = +1\\}\\)."),
        NotationItem("""\mathfrak{so}(3)""", "Lie algebra of \\(SO(3)\\): the 3D vector space of \\(3\\times 3\\) skew-symmetric matrices \\([\\boldsymbol{\\phi}]_\\times\\)."),
        NotationItem("""[\cdot]_\times,\; (\cdot)^\vee""", "Hat and vee isomorphisms between \\(\\mathbb{R}^3\\) and \\(\\mathfrak{so}(3)\\)."),
        NotationItem("""\mathrm{Exp},\; \mathrm{Log}""", "Capitalized Solà maps: \\(\\mathrm{Exp}(\\boldsymbol{\\phi}) \\triangleq \\exp([\\boldsymbol{\\phi}]_\\times) \\in SO(3)\\) and \\(\\mathrm{Log}(R) \\triangleq \\log(R)^\\vee \\in \\mathbb{R}^3\\)."),
        NotationItem("""\boldsymbol{\phi} = \theta\mathbf{u}""", "Rotation vector (axis–angle) with angle \\(\\theta = \\|\\boldsymbol{\\phi}\\| \\in [0, \\pi]\\) and unit axis \\(\\mathbf{u}\\)."),
        NotationItem("""\boxplus,\; \boxminus""", "Right manifold perturbation \\(R \\boxplus \\delta = R\\,\\mathrm{Exp}(\\delta)\\) and difference \\(R_2 \\boxminus R_1 = \\mathrm{Log}(R_1^\\top R_2)\\)."),
        NotationItem("""J_r(\boldsymbol{\phi})""", "Right Jacobian of \\(SO(3)\\) mapping perturbations in \\(\\mathbb{R}^3\\) to local body tangent increments.")
    ),
    blocks = listOf(
        // 2.1
        TextbookBlock.Heading("2.1", "Why 3D Orientation Cannot Live in Flat Euclidean Space"),
        TextbookBlock.Prose(
            """For 3D translation, life is simple: position \(\mathbf{p} \in \mathbb{R}^3\) lives in a flat vector space. Moving \(1\text{ m}\) East and then \(1\text{ m}\) North puts you in the exact same spot as moving North first and then East (\(\Delta\mathbf{p}_1 + \Delta\mathbf{p}_2 = \Delta\mathbf{p}_2 + \Delta\mathbf{p}_1\)).

3D rotations break this intuition completely. Hold your phone flat on your palm facing up and try two sequences (using Android's body frame: \(+X\) right, \(+Y\) top bezel, \(+Z\) out of screen):
• **Sequence 1:** Rotate \(+90^\circ\) around \(+X\) (tilt top bezel toward you, Roll \(\phi\)), then \(+90^\circ\) around \(+Y\) (tilt right edge down, Pitch \(\theta\)).
• **Sequence 2:** Rotate \(+90^\circ\) around \(+Y\) first, then \(+90^\circ\) around \(+X\).

Your phone ends up in two completely different orientations! **3D rotations do not commute** (\(R_1 R_2 \neq R_2 R_1\)), and the set of all 3D orientations is not a flat vector space—it is a smooth, curved 3-dimensional manifold equipped with a group product, known as the **Lie group \(SO(3)\)**."""
        ),
        TextbookBlock.Equation(
            latex = """SO(3) \triangleq \left\{ R \in \mathbb{R}^{3\times 3} \;\middle|\; R^\top R = I,\; \det(R) = +1 \right\}""",
            caption = "A 3×3 matrix has 9 numbers, minus 6 independent constraints from the symmetric equation RᵀR = I, leaving exactly 3 degrees of freedom. det(R) = +1 excludes mirror reflections."
        ),
        TextbookBlock.Callout(
            kind = CalloutKind.INTUITION,
            title = "Think of Earth's Surface (S²), One Dimension Up",
            body = """You cannot cover a globe with a single flat coordinate grid without singularities—longitude degenerates at the North and South Poles. Exactly the same topological theorem applies to \(SO(3)\): **no 3-parameter coordinate chart** (such as roll–pitch–yaw Euler angles) can cover all of \(SO(3)\) smoothly without singularities! That is why modern robotics represents the state directly on the manifold \(SO(3)\) (or its unit-quaternion double cover \(S^3\)) and only uses 3D vectors in the **local tangent space**."""
        ),

        // 2.2
        TextbookBlock.Heading("2.2", "From RᵀR = I to the Lie Algebra so(3) & Rigid-Body Kinematics"),
        TextbookBlock.Prose(
            """Where does the famous rigid-body kinematic equation \(\dot{R} = R[\boldsymbol{\omega}_B]_\times\) actually come from? Remarkably, it falls straight out of differentiating the orthogonality constraint \(R(t)^\top R(t) = I\) with respect to time—nothing is assumed or pulled out of a hat."""
        ),
        TextbookBlock.Equation(
            latex = """\dot{R}_{WB}(t) = R_{WB}(t)\,[\boldsymbol{\omega}_B(t)]_\times, \qquad [\boldsymbol{\omega}_B]_\times \in \mathfrak{so}(3)""",
            caption = "Fundamental rotational kinematics on SO(3): body-frame angular velocity multiplies on the right."
        ),
        TextbookBlock.Derivation(
            title = """Deriving \(\mathfrak{so}(3)\) and \(\dot{R} = R[\boldsymbol{\omega}_B]_\times\) by differentiating \(R^\top R = I\)""",
            steps = listOf(
                DerivationStep(
                    prose = """For any smooth trajectory \(R(t) \in SO(3)\), the matrix remains orthogonal at every instant \(t\): \(R(t)^\top R(t) = I\). Differentiate both sides using the product rule:""",
                    equationLatex = """\dot{R}^\top R + R^\top \dot{R} = \mathbf{0} \implies \left(R^\top \dot{R}\right)^\top = -\left(R^\top \dot{R}\right)"""
                ),
                DerivationStep(
                    prose = """This proves that the matrix \(\Omega \triangleq R^\top \dot{R}\) is **necessarily skew-symmetric** (\(\Omega^\top = -\Omega\)). Every \(3\times 3\) skew-symmetric matrix has zeros on its diagonal and only **3 independent entries**, which we pack into a vector \(\boldsymbol{\omega}_B \in \mathbb{R}^3\) via the hat operator:""",
                    equationLatex = """R^\top \dot{R} = [\boldsymbol{\omega}_B]_\times = \begin{bmatrix} 0 & -\omega_z & \omega_y \\ \omega_z & 0 & -\omega_x \\ -\omega_y & \omega_x & 0 \end{bmatrix} \in \mathfrak{so}(3)"""
                ),
                DerivationStep(
                    prose = """Left-multiplying both sides by \(R\) (using \(R R^\top = I\)) yields \(\dot{R} = R[\boldsymbol{\omega}_B]_\times\). To verify the physical meaning of \(\boldsymbol{\omega}_B\), differentiate a point \(\mathbf{p}_W(t) = R(t)\mathbf{p}_B\) rigidly attached to the body (\(\dot{\mathbf{p}}_B = \mathbf{0}\)):""",
                    equationLatex = """\dot{\mathbf{p}}_W = \dot{R}\,\mathbf{p}_B = R\,[\boldsymbol{\omega}_B]_\times \mathbf{p}_B = R\,(\boldsymbol{\omega}_B \times \mathbf{p}_B) = (R\boldsymbol{\omega}_B) \times (R\mathbf{p}_B) = \boldsymbol{\omega}_W \times \mathbf{p}_W"""
                ),
                DerivationStep(
                    prose = """Notice the Adjoint identity that just appeared: \(\boldsymbol{\omega}_W = R\boldsymbol{\omega}_B\) satisfies \([\boldsymbol{\omega}_W]_\times = R[\boldsymbol{\omega}_B]_\times R^\top\), giving the equivalent world-frame (left-multiplied) form \(\dot{R} = [\boldsymbol{\omega}_W]_\times R\). Because a smartphone gyroscope is bolted to the phone body, it measures \(\boldsymbol{\omega}_B\), so we multiply on the **right**."""
                )
            )
        ),

        // 2.3
        TextbookBlock.Heading("2.3", "Solving the ODE: The Exponential Map & Rodrigues' Formula"),
        TextbookBlock.Prose(
            """Suppose your gyroscope samples \(\boldsymbol{\omega}_k\) at \(400\text{ Hz}\) (\(\Delta t = 2.5\text{ ms}\)). Over that tiny interval, treat \(\boldsymbol{\omega}_k\) as constant. Just as the scalar ODE \(\dot{x} = x a\) has exact solution \(x(t+\Delta t) = x(t)e^{a\Delta t}\), the matrix ODE \(\dot{R} = R[\boldsymbol{\omega}_k]_\times\) has exact closed-form solution:"""
        ),
        TextbookBlock.Equation(
            latex = """R_{k+1} = R_k\,\mathrm{Exp}(\boldsymbol{\omega}_k \Delta t) = R_k \exp\!\left([\boldsymbol{\omega}_k]_\times \Delta t\right)""",
            caption = """Exact constant-rate integration step on \(SO(3)\). Unlike naive matrix addition \(R + R[\boldsymbol{\omega}]_\times \Delta t\), this stays on the manifold to machine precision."""
        ),
        TextbookBlock.Prose(
            """Remarkably, we do **not** need an infinite power series to compute the \(3\times 3\) matrix exponential \(\mathrm{Exp}(\boldsymbol{\phi}) \triangleq \exp([\boldsymbol{\phi}]_\times)\) where \(\boldsymbol{\phi} = \boldsymbol{\omega}_k \Delta t = \theta\mathbf{u}\). It collapses into a closed-form 3-term expression called **Rodrigues' rotation formula**:"""
        ),
        TextbookBlock.Equation(
            latex = """\mathrm{Exp}(\boldsymbol{\phi}) = \exp([\boldsymbol{\phi}]_\times) = I + \frac{\sin\theta}{\theta}[\boldsymbol{\phi}]_\times + \frac{1-\cos\theta}{\theta^2}[\boldsymbol{\phi}]_\times^2, \qquad \theta = \|\boldsymbol{\phi}\|""",
            caption = "Rodrigues' formula: the capitalized exponential map from the flat tangent space R³ onto the curved manifold SO(3)."
        ),
        TextbookBlock.Derivation(
            title = "Deriving Rodrigues' formula via Cayley–Hamilton",
            steps = listOf(
                DerivationStep(
                    prose = """Write \(\boldsymbol{\phi} = \theta\mathbf{u}\) with \(\|\mathbf{u}\| = 1\), and start from the definition of the matrix exponential:""",
                    equationLatex = """\exp(\theta[\mathbf{u}]_\times) = I + \theta[\mathbf{u}]_\times + \frac{\theta^2}{2!}[\mathbf{u}]_\times^2 + \frac{\theta^3}{3!}[\mathbf{u}]_\times^3 + \frac{\theta^4}{4!}[\mathbf{u}]_\times^4 + \cdots"""
                ),
                DerivationStep(
                    prose = """Using the vector triple product \(\mathbf{u} \times (\mathbf{u} \times \mathbf{v}) = (\mathbf{u}^\top \mathbf{v})\mathbf{u} - (\mathbf{u}^\top\mathbf{u})\mathbf{v}\), we find \([\mathbf{u}]_\times^2 = \mathbf{u}\mathbf{u}^\top - I\). Multiplying once more by \([\mathbf{u}]_\times\) (using \([\mathbf{u}]_\times \mathbf{u} = \mathbf{u}\times\mathbf{u} = \mathbf{0}\)) gives the key cyclic identity:""",
                    equationLatex = """[\mathbf{u}]_\times^3 = -[\mathbf{u}]_\times, \qquad [\mathbf{u}]_\times^4 = -[\mathbf{u}]_\times^2, \qquad [\mathbf{u}]_\times^5 = +[\mathbf{u}]_\times, \;\ldots"""
                ),
                DerivationStep(
                    prose = """Every higher power reduces back to \([\mathbf{u}]_\times\) or \([\mathbf{u}]_\times^2\)! Group the odd powers and even powers separately:""",
                    equationLatex = """\exp(\theta[\mathbf{u}]_\times) = I + \underbrace{\left(\theta - \frac{\theta^3}{3!} + \frac{\theta^5}{5!} - \cdots\right)}_{\sin\theta}[\mathbf{u}]_\times + \underbrace{\left(\frac{\theta^2}{2!} - \frac{\theta^4}{4!} + \frac{\theta^6}{6!} - \cdots\right)}_{1 - \cos\theta}[\mathbf{u}]_\times^2"""
                ),
                DerivationStep(
                    prose = """Substituting \([\mathbf{u}]_\times = [\boldsymbol{\phi}]_\times/\theta\) recovers Rodrigues' formula. For numerical safety at small angles, our `core-math` library uses the Taylor series \(\frac{\sin\theta}{\theta} \approx 1 - \frac{\theta^2}{6} + \frac{\theta^4}{120}\) and \(\frac{1-\cos\theta}{\theta^2} \approx \frac{1}{2} - \frac{\theta^2}{24} + \frac{\theta^4}{720}\) to eliminate cancellation and \(0/0\)."""
                )
            )
        ),

        // 2.4
        TextbookBlock.Heading("2.4", "Euler Angles & Why Gimbal Lock Happens"),
        TextbookBlock.Prose(
            """Why not just store three intuitive numbers—**yaw** (\(\psi\)), **pitch** (\(\theta\)), and **roll** (\(\phi\)) (scalar Euler angles in this section, distinct from the axis–angle vector \(\boldsymbol{\phi} = \theta\mathbf{u}\))—using intrinsic Z–Y–X Euler angles \(R = R_z(\psi)R_y(\theta)R_x(\phi)\), and integrate \((\dot{\phi}, \dot{\theta}, \dot{\psi})\) directly from the gyroscope?

Because the gyroscope measures angular velocity along the phone's *body* axes, whereas \(\dot{\psi}\), \(\dot{\theta}\), and \(\dot{\phi}\) occur around three *non-orthogonal* intermediate gimbal axes! Converting \(\boldsymbol{\omega}_B\) into Euler rates requires inverting a \(3\times 3\) matrix whose determinant vanishes at \(\theta = \pm 90^\circ\):"""
        ),
        TextbookBlock.Equation(
            latex = """\begin{bmatrix} \dot{\phi} \\ \dot{\theta} \\ \dot{\psi} \end{bmatrix} = \begin{bmatrix} 1 & \sin\phi\tan\theta & \cos\phi\tan\theta \\ 0 & \cos\phi & -\sin\phi \\ 0 & \sin\phi\sec\theta & \cos\phi\sec\theta \end{bmatrix} \boldsymbol{\omega}_B""",
            caption = "Z–Y–X Euler kinematic ODE. As pitch approaches ±90°, both tan(θ) and sec(θ) = 1/cos(θ) diverge to infinity."
        ),
        TextbookBlock.Derivation(
            title = "Deriving the Euler-rate matrix and exposing det(M) = cos(θ)",
            steps = listOf(
                DerivationStep(
                    prose = """Total angular velocity is the vector sum of the three gimbal rates, each rotated forward into the final body frame \(\{B\}\): roll \(\dot{\phi}\) is already about body \(\mathbf{e}_x\); pitch \(\dot{\theta}\) is rotated through \(R_x^\top(\phi)\); yaw \(\dot{\psi}\) is rotated through \(R_x^\top(\phi)R_y^\top(\theta)\):""",
                    equationLatex = """\boldsymbol{\omega}_B = \dot{\phi}\,\mathbf{e}_x + R_x^\top(\phi)\,\dot{\theta}\,\mathbf{e}_y + R_x^\top(\phi)R_y^\top(\theta)\,\dot{\psi}\,\mathbf{e}_z"""
                ),
                DerivationStep(
                    prose = """Expanding those three columns forms the forward kinematic matrix \(M(\phi,\theta)\):""",
                    equationLatex = """\boldsymbol{\omega}_B = \underbrace{\begin{bmatrix} 1 & 0 & -\sin\theta \\ 0 & \cos\phi & \sin\phi\cos\theta \\ 0 & -\sin\phi & \cos\phi\cos\theta \end{bmatrix}}_{M(\phi,\theta)} \begin{bmatrix} \dot{\phi} \\ \dot{\theta} \\ \dot{\psi} \end{bmatrix}"""
                ),
                DerivationStep(
                    prose = """Take the determinant of \(M(\phi,\theta)\) along the first column:""",
                    equationLatex = """\det M(\phi,\theta) = \cos^2\phi\cos\theta + \sin^2\phi\cos\theta = \cos\theta"""
                ),
                DerivationStep(
                    prose = """At \(\theta = \pm 90^\circ\), \(\det M = 0\) and the first and third columns become collinear (\([1,0,0]^\top\) and \([\mp 1,0,0]^\top\)): the outer yaw axis and inner roll axis have aligned (**gimbal lock**). Inverting \(M\) introduces \(1/\cos\theta = \sec\theta\), blowing up finite gyro rates into massive numerical errors."""
                )
            )
        ),
        TextbookBlock.LabCheckpoint(
            title = "Trigger Gimbal Lock Live on Your Phone",
            prompt = """Open the **Euler vs SO(3)** lab (try **Overlay** mode so even a \(2^\circ\) split stands out!). Tap **Zero Pose**, hold the phone flat, and pitch it smoothly past vertical (\(\pm 90^\circ\)). Watch \(|\sec\theta|\) shoot into the red and the amber Euler rig stall or snap away from the cyan \(SO(3)\) rig—while \(\|R^\top R - I\|_F\) stays near \(10^{-15}\).""",
            buttonLabel = "Launch Euler vs SO(3) Lab",
            targetLabKey = "euler"
        ),

        // 2.5
        TextbookBlock.Heading("2.5", "Geometry of so(3): The π-Ball, ⊞/⊟ & Right Jacobian"),
        TextbookBlock.Prose(
            """The capitalized **logarithm map** \(\boldsymbol{\phi} = \mathrm{Log}(R) \triangleq \log(R)^\vee = \theta\mathbf{u} \in \mathbb{R}^3\) inverts Rodrigues' formula, mapping every rotation \(R \in SO(3)\) to a single vector inside the **solid 3D ball of radius \(\pi\)** (angles \(0^\circ\) to \(180^\circ\)).

Two subtle geometric facts make this ball far richer than ordinary \(\mathbb{R}^3\):
• **Antipodal identification:** Rotating \(+180^\circ\) around \(+\mathbf{u}\) lands on the exact same physical orientation as rotating \(-180^\circ\) around \(+\mathbf{u}\) (i.e. \(+180^\circ\) around \(-\mathbf{u}\)). Therefore opposite points on the sphere surface are glued together (\(+\pi\mathbf{u} \sim -\pi\mathbf{u}\)). As you rotate past \(180^\circ\), the point \(\boldsymbol{\phi}\) hits the boundary and instantly teleports to the antipodal point on the far side!
• **Curved tangent metric:** Because \(SO(3)\) is curved, we cannot add small error vectors directly to \(\boldsymbol{\phi}\). Following Joan Solà's *Micro Lie Theory*, we define **manifold boxplus (\(\boxplus\)) and boxminus (\(\boxminus\))** using capitalized \(\mathrm{Exp}\) and \(\mathrm{Log}\):"""
        ),
        TextbookBlock.Equation(
            latex = """R \boxplus \delta\boldsymbol{\phi} \triangleq R\,\mathrm{Exp}(\delta\boldsymbol{\phi}) = R\exp([\delta\boldsymbol{\phi}]_\times), \qquad R_2 \boxminus R_1 \triangleq \mathrm{Log}\!\left(R_1^\top R_2\right) = \log\!\left(R_1^\top R_2\right)^\vee""",
            caption = "Right manifold perturbation and difference. The norm ‖R₂ ⊟ R₁‖ is the exact geodesic angle (shortest rotation) separating R₁ and R₂."
        ),
        TextbookBlock.Diagram(
            svg = """
                <svg viewBox="0 0 600 245" xmlns="http://www.w3.org/2000/svg" font-family="-apple-system, Roboto, sans-serif">
                  <defs>
                    <marker id="c2-ac" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="6" markerHeight="6" orient="auto-start-reverse"><path d="M 0 1 L 10 5 L 0 9 z" fill="#22D3EE"/></marker>
                    <marker id="c2-aa" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="6" markerHeight="6" orient="auto-start-reverse"><path d="M 0 1 L 10 5 L 0 9 z" fill="#FBBF24"/></marker>
                    <marker id="c2-am" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="6" markerHeight="6" orient="auto-start-reverse"><path d="M 0 1 L 10 5 L 0 9 z" fill="#C084FC"/></marker>
                  </defs>
                  <rect x="0" y="0" width="600" height="245" rx="10" fill="#0B101B"/>
                  <!-- Panel 1: SO(3) Manifold + Tangent Plane -->
                  <rect x="10" y="10" width="315" height="225" rx="8" fill="#131B2E" stroke="#283550"/>
                  <text x="22" y="29" fill="#38BDF8" font-size="11" font-weight="700" letter-spacing="0.8">SO(3) MANIFOLD &amp; TANGENT SPACE</text>
                  <!-- Curved SO(3) surface -->
                  <path d="M 32 198 C 90 120 225 118 302 192 C 230 218 100 218 32 198 Z" fill="#1B263F" stroke="#38BDF8" stroke-width="1.6" opacity="0.9"/>
                  <path d="M 65 186 Q 165 135 270 184" fill="none" stroke="#38BDF8" stroke-width="1" stroke-dasharray="3 3" opacity="0.6"/>
                  <text x="252" y="209" fill="#38BDF8" font-size="11.5" font-weight="700">SO(3)</text>
                  <!-- Tangent plane at R -->
                  <polygon points="78,108 214,68 286,102 150,142" fill="#0F172A" fill-opacity="0.82" stroke="#FBBF24" stroke-width="1.4"/>
                  <text x="206" y="83" fill="#FBBF24" font-size="10.5" font-weight="700">T_R SO(3) ≅ so(3)</text>
                  <!-- Base point R -->
                  <circle cx="152" cy="140" r="4.5" fill="#F8FAFC"/>
                  <text x="137" y="156" fill="#F8FAFC" font-size="11.5" font-weight="700">R</text>
                  <!-- Tangent vector delta_phi -->
                  <line x1="152" y1="140" x2="218" y2="108" stroke="#FBBF24" stroke-width="2.4" marker-end="url(#c2-aa)"/>
                  <text x="172" y="114" fill="#FBBF24" font-size="11" font-weight="700">δφ</text>
                  <!-- Exp map curving down onto manifold -->
                  <path d="M 222 108 Q 248 134 234 166" fill="none" stroke="#22D3EE" stroke-width="2" marker-end="url(#c2-ac)"/>
                  <text x="247" y="139" fill="#22D3EE" font-size="10.5" font-weight="700">Exp</text>
                  <!-- Target point R boxplus delta_phi -->
                  <circle cx="231" cy="171" r="4.5" fill="#22D3EE"/>
                  <text x="180" y="188" fill="#22D3EE" font-size="11" font-weight="700">R ⊞ δφ</text>
                  <!-- Geodesic arc on manifold -->
                  <path d="M 155 142 Q 196 150 227 169" fill="none" stroke="#22C55E" stroke-width="2.2"/>
                  <text x="24" y="224" fill="#94A3B8" font-size="10">Geodesic distance: ‖(R⊞δφ) ⊟ R‖ = ‖δφ‖</text>

                  <!-- Panel 2: pi-ball Antipodal Identification -->
                  <rect x="335" y="10" width="255" height="225" rx="8" fill="#131B2E" stroke="#283550"/>
                  <text x="347" y="29" fill="#C084FC" font-size="11" font-weight="700" letter-spacing="0.8">so(3) π-BALL &amp; ANTIPODAL WRAP</text>
                  <!-- Outer radius-pi sphere -->
                  <circle cx="462" cy="126" r="72" fill="#0F172A" stroke="#C084FC" stroke-width="1.8" stroke-dasharray="5 3"/>
                  <ellipse cx="462" cy="126" rx="72" ry="22" fill="none" stroke="#283550" stroke-width="1.2"/>
                  <circle cx="462" cy="126" r="3.5" fill="#94A3B8"/>
                  <text x="468" y="122" fill="#94A3B8" font-size="10">0 (I)</text>
                  <!-- Trajectory vector reaching +pi*u -->
                  <line x1="462" y1="126" x2="520" y2="88" stroke="#22D3EE" stroke-width="2.4" marker-end="url(#c2-ac)"/>
                  <circle cx="523" cy="86" r="4.5" fill="#F43F5E"/>
                  <text x="530" y="83" fill="#F43F5E" font-size="10.5" font-weight="700">+πu</text>
                  <!-- Antipodal point -pi*u -->
                  <circle cx="401" cy="166" r="4.5" fill="#22C55E"/>
                  <text x="366" y="177" fill="#22C55E" font-size="10.5" font-weight="700">−πu</text>
                  <!-- Teleport dashed line -->
                  <path d="M 521 89 C 510 148 450 178 407 167" fill="none" stroke="#C084FC" stroke-width="1.7" stroke-dasharray="4 3" marker-end="url(#c2-am)"/>
                  <text x="462" y="216" fill="#CBD5E1" font-size="10.5" text-anchor="middle">‖φ‖ = π: +πu ≡ −πu (same rotation)</text>
                </svg>
            """.trimIndent(),
            caption = """Left: Exponential and logarithmic maps between curved \(SO(3)\) and its local tangent space \(\mathfrak{so}(3)\). Right: The solid \(\pi\)-ball chart with antipodal boundary gluing \(+\pi\mathbf{u} \sim -\pi\mathbf{u}\)."""
        ),
        TextbookBlock.Prose(
            """Furthermore, if you track the rotation vector \(\boldsymbol{\phi}(t) = \mathrm{Log}(R(t))\) inside the \(\pi\)-ball as the phone rotates, its time derivative \(\dot{\boldsymbol{\phi}}\) is **not** equal to \(\boldsymbol{\omega}_B\) once \(\theta\) is large! They are linked by the **inverse right Jacobian** \(J_r^{-1}(\boldsymbol{\phi})\):"""
        ),
        TextbookBlock.Equation(
            latex = """\dot{\boldsymbol{\phi}} = J_r^{-1}(\boldsymbol{\phi})\,\boldsymbol{\omega}_B, \qquad \mathrm{Exp}(\boldsymbol{\phi} + \delta\boldsymbol{\phi}) \approx \mathrm{Exp}(\boldsymbol{\phi})\,\mathrm{Exp}\!\left(J_r(\boldsymbol{\phi})\,\delta\boldsymbol{\phi}\right)""",
            caption = """The right Jacobian \(J_r(\boldsymbol{\phi})\) translates small perturbations in the global rotation vector into local body-frame tangent steps."""
        ),
        TextbookBlock.Derivation(
            title = """Closed-form Right Jacobian \(J_r(\boldsymbol{\phi})\) and its inverse \(J_r^{-1}(\boldsymbol{\phi})\)""",
            steps = listOf(
                DerivationStep(
                    prose = """For a rotation vector \(\boldsymbol{\phi} = \theta\mathbf{u}\), perturbing \(\boldsymbol{\phi} \to \boldsymbol{\phi} + \delta\boldsymbol{\phi}\) produces a body-frame increment \(J_r(\boldsymbol{\phi})\delta\boldsymbol{\phi}\), where the **right Jacobian** has the closed form:""",
                    equationLatex = """J_r(\boldsymbol{\phi}) = I - \frac{1-\cos\theta}{\theta^2}[\boldsymbol{\phi}]_\times + \frac{\theta - \sin\theta}{\theta^3}[\boldsymbol{\phi}]_\times^2"""
                ),
                DerivationStep(
                    prose = """Its analytical inverse (used to map body angular rate \(\boldsymbol{\omega}_B\) into Lie-algebra velocity \(\dot{\boldsymbol{\phi}} = J_r^{-1}(\boldsymbol{\phi})\boldsymbol{\omega}_B\)) can be written in the singularity-free half-angle form using \(\frac{1+\cos\theta}{2\theta\sin\theta} = \frac{\cot(\theta/2)}{2\theta}\):""",
                    equationLatex = """J_r^{-1}(\boldsymbol{\phi}) = I + \frac{1}{2}[\boldsymbol{\phi}]_\times + \left(\frac{1}{\theta^2} - \frac{\cot(\theta/2)}{2\theta}\right)[\boldsymbol{\phi}]_\times^2"""
                ),
                DerivationStep(
                    prose = """Notice that \(J_r^{-1}(\boldsymbol{\phi})\) remains completely **smooth and finite at \(\theta = \pi\)** (where \(\cot(\pi/2) = 0\), giving \(J_r^{-1}(\pi\mathbf{u}) = I + \frac{\pi}{2}[\mathbf{u}]_\times + [\mathbf{u}]_\times^2\)); singularities occur only at \(\theta = 2\pi k\) (\(k \ge 1\)). Near \(\theta \to 0\), \(J_r(\mathbf{0}) = J_r^{-1}(\mathbf{0}) = I\), so \(\dot{\boldsymbol{\phi}} \approx \boldsymbol{\omega}_B\), whereas at large \(\theta\) (e.g. \(120^\circ\)) applying \(\boldsymbol{\omega}_B\) *perpendicular* to \(\boldsymbol{\phi}\) deflects \(\dot{\boldsymbol{\phi}}\) both sideways and outward in magnitude!"""
                )
            )
        ),
        TextbookBlock.LabCheckpoint(
            title = """Explore the \(\pi\)-Ball, Antipodal Jumps & \(J_r^{-1}(\boldsymbol{\phi})\)""",
            prompt = """Open the **so(3) π-Ball** lab and tap **Zero Pose**.
• Rotate steadily around \(+Z\) past \(180^\circ\): watch the cyan arrow \(\boldsymbol{\phi}\) hit the sphere shell and teleport to the opposite pole while **π-Jumps** increments.
• Stop at \(\theta \approx 120^\circ\), then twist around an axis *perpendicular* to \(\boldsymbol{\phi}\): watch the amber tangent arrow \(\dot{\boldsymbol{\phi}} = J_r^{-1}\boldsymbol{\omega}\) swing at an angle and watch \(\|\dot{\boldsymbol{\phi}} - \boldsymbol{\omega}\|\) spike!""",
            buttonLabel = "Launch so(3) π-Ball Lab",
            targetLabKey = "pi_ball"
        ),

        // 2.6
        TextbookBlock.Heading("2.6", "Non-Commutativity, Lie Brackets & Coning Error (BCH)"),
        TextbookBlock.Prose(
            """Suppose an embedded flight controller or robot samples its gyro at \(400\text{ Hz}\), integrates the raw gyro increments over a coarse window \(\Delta\boldsymbol{\theta} = \sum_i \boldsymbol{\omega}_i \delta t_i\), and updates its orientation once at \(10\text{ Hz}\) via \(R_{\text{coarse}} \leftarrow R_{\text{coarse}}\,\mathrm{Exp}(\Delta\boldsymbol{\theta})\).

Is that exact? The **Baker–Campbell–Hausdorff (BCH)** formula gives the exact answer for combining two matrix exponentials:"""
        ),
        TextbookBlock.Equation(
            latex = """\exp(A)\exp(B) = \exp\!\left(A + B + \frac{1}{2}[A, B] + \frac{1}{12}[A, [A, B]] - \frac{1}{12}[B, [A, B]] + \cdots\right)""",
            caption = "BCH expansion. The commutator [A, B] = AB − BA (the Lie bracket) measures the failure of A and B to commute."
        ),
        TextbookBlock.Derivation(
            title = "Proving the Lie bracket on so(3) is the 3D cross product",
            steps = listOf(
                DerivationStep(
                    prose = """Let \(A = [\mathbf{a}]_\times\) and \(B = [\mathbf{b}]_\times\) in \(\mathfrak{so}(3)\). Apply the commutator \([A, B] = AB - BA\) to an arbitrary vector \(\mathbf{v} \in \mathbb{R}^3\):""",
                    equationLatex = """\left([\mathbf{a}]_\times[\mathbf{b}]_\times - [\mathbf{b}]_\times[\mathbf{a}]_\times\right)\mathbf{v} = \mathbf{a}\times(\mathbf{b}\times\mathbf{v}) - \mathbf{b}\times(\mathbf{a}\times\mathbf{v})"""
                ),
                DerivationStep(
                    prose = """By the Jacobi identity of the 3D cross product, \(\mathbf{a}\times(\mathbf{b}\times\mathbf{v}) + \mathbf{b}\times(\mathbf{v}\times\mathbf{a}) + \mathbf{v}\times(\mathbf{a}\times\mathbf{b}) = \mathbf{0}\), which rearranges directly to:""",
                    equationLatex = """\left[[\mathbf{a}]_\times,\, [\mathbf{b}]_\times\right] = [\mathbf{a} \times \mathbf{b}]_\times"""
                ),
                DerivationStep(
                    prose = """Now apply BCH to two sequential gyro steps \(\mathbf{a} = \boldsymbol{\omega}_1 \delta t\) and \(\mathbf{b} = \boldsymbol{\omega}_2 \delta t\):""",
                    equationLatex = """\mathrm{Exp}(\boldsymbol{\omega}_1\delta t)\,\mathrm{Exp}(\boldsymbol{\omega}_2\delta t) \approx \mathrm{Exp}\!\left(\,(\boldsymbol{\omega}_1 + \boldsymbol{\omega}_2)\delta t + \tfrac{1}{2}(\boldsymbol{\omega}_1 \times \boldsymbol{\omega}_2)\delta t^2\,\right)"""
                ),
                DerivationStep(
                    prose = """Look at that extra term \(\frac{1}{2}(\boldsymbol{\omega}_1 \times \boldsymbol{\omega}_2)\delta t^2\)!
• If you rotate about a **single fixed axis**, \(\boldsymbol{\omega}_1 \parallel \boldsymbol{\omega}_2 \implies \boldsymbol{\omega}_1 \times \boldsymbol{\omega}_2 = \mathbf{0}\), so coarse averaging is **100% exact**!
• If you wobble the phone in a **coning circle** (oscillating roll \(\omega_x\) and pitch \(\omega_y\) \(90^\circ\) out of phase), \(\boldsymbol{\omega}_1 \times \boldsymbol{\omega}_2\) points **steadily along \(+Z\)** on every single cycle! Dropping that Lie-bracket term makes the coarse integrator drift systematically in yaw—the classic inertial navigation **coning error**."""
                )
            )
        ),
        TextbookBlock.LabCheckpoint(
            title = "Measure Commuting (0°) vs. Coning Drift Live",
            prompt = """Open the **Δt Coning** lab, set decimation to **50×**, and tap **Zero Pose**:
• **Test 1 (Commuting):** Spin the phone back and forth briskly around \(+Z\) only (varying speed!). Notice **Coning Err** stays right at **\(0.00^\circ\)**!
• **Test 2 (Non-commuting):** Now stir the phone in a quick circular cone (roll + pitch out of phase, like swirling a glass of water). Watch the purple coarse rig drift steadily away in yaw as the ignored \(\frac{1}{2}\boldsymbol{\omega}_1 \times \boldsymbol{\omega}_2\,\Delta t^2\) Lie-bracket error piles up!""",
            buttonLabel = "Launch Δt Coning Lab",
            targetLabKey = "coning"
        )
    ),
    selfChecks = listOf(
        SelfCheckQuestion(
            question = """Why can't we integrate rotation matrices with simple first-order Euler matrix addition \(R_{k+1} = R_k + R_k[\boldsymbol{\omega}_k]_\times \Delta t\)?""",
            answer = """Because \(SO(3)\) is **curved**! Adding a tangent step in ambient \(\mathbb{R}^{3\times 3}\) steps *off* the manifold: \((I + [\boldsymbol{\omega}]_\times\Delta t)^\top(I + [\boldsymbol{\omega}]_\times\Delta t) = I + [\boldsymbol{\omega}]_\times^\top[\boldsymbol{\omega}]_\times \Delta t^2 \neq I\). On every step, the columns stretch and lose orthogonality, inflating \(\det(R) > 1\) and shearing your 3D frame. The exponential map \(\mathrm{Exp}(\boldsymbol{\omega}\Delta t)\) bends the tangent step cleanly back onto the curved surface of \(SO(3)\)."""
        ),
        SelfCheckQuestion(
            question = """In the Δt Coning lab at 60× decimation, suppose you spin the phone about \(+Z\), accelerate sharply, brake, and reverse direction—all around \(+Z\). Why is the coning error still zero?""",
            answer = """Because every angular velocity vector \(\boldsymbol{\omega}_i = [0, 0, \omega_{z,i}]^\top\) is parallel to every other \(\boldsymbol{\omega}_j\)! Therefore every Lie bracket \([\boldsymbol{\omega}_i, \boldsymbol{\omega}_j] = \boldsymbol{\omega}_i \times \boldsymbol{\omega}_j = \mathbf{0}\), every higher BCH commutator vanishes identically, and \(\prod_i \mathrm{Exp}(\boldsymbol{\omega}_i \delta t_i) = \mathrm{Exp}\!\left(\sum_i \boldsymbol{\omega}_i \delta t_i\right)\) is exact—even when speed varies arbitrarily!"""
        ),
        SelfCheckQuestion(
            question = """Why does the π-ball representation \(\boldsymbol{\phi} = \mathrm{Log}(R)\) show a sudden discontinuous jump at \(\theta = 180^\circ\) even though the phone's physical rotation is completely smooth?""",
            answer = """The discontinuity is a property of the **coordinate chart** \(\mathrm{Log} : SO(3) \to B_\pi(0)\), not the physical motion! Because \(+\pi\mathbf{u}\) and \(-\pi\mathbf{u}\) represent the exact same rotation matrix \(R = 2\mathbf{u}\mathbf{u}^\top - I\), the manifold \(SO(3)\) has no boundary—crossing \(180^\circ\) simply wraps seamlessly through the glued antipodal point. This is why we store and propagate state on \(SO(3)\) (or unit quaternions) rather than integrating \(\boldsymbol{\phi}\) directly."""
        )
    )
)
