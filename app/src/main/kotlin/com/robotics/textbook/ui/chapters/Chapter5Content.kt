package com.robotics.textbook.ui.chapters

import com.robotics.textbook.ui.components.CalloutKind
import com.robotics.textbook.ui.components.DerivationStep
import com.robotics.textbook.ui.components.NotationItem
import com.robotics.textbook.ui.components.SelfCheckQuestion
import com.robotics.textbook.ui.components.TextbookBlock
import com.robotics.textbook.ui.components.TextbookChapter

val CHAPTER_5_TEXTBOOK = TextbookChapter(
    number = 5,
    title = "Filtering on Manifolds (ES-EKF)",
    subtitle = "Uniting Chapters 1–4 into modern attitude estimation: Mahony's nonlinear complementary filter on SO(3), Joan Solà's 6-DOF Error-State Extended Kalman Filter, online gyro-bias estimation, and geometric observability.",
    prerequisites = "Chapters 1–4 (SO(3) kinematics, ⊞/⊟ perturbations, Allan variance noise models, Wahba vector geometry) and basic Bayes/Kalman filtering.",
    notation = listOf(
        NotationItem("""\hat{R}_{WB} \in SO(3),\; \hat{\mathbf{b}}_g""", "Nominal attitude and gyro-bias estimates propagated at full IMU rate."),
        NotationItem("""\delta\mathbf{x} = [\delta\boldsymbol{\theta};\; \delta\mathbf{b}_g] \in \mathbb{R}^6""", "Small tangent **error state**: \\(R_{\\text{true}} = \\hat{R}\\boxplus\\delta\\boldsymbol{\\theta}\\), \\(\\mathbf{b}_g = \\hat{\\mathbf{b}}_g + \\delta\\mathbf{b}_g\\)."),
        NotationItem("""P \in \mathbb{R}^{6\times 6}""", "Error-state covariance matrix \\(\\mathbb{E}[\\delta\\mathbf{x}\\,\\delta\\mathbf{x}^\\top]\\)."),
        NotationItem("""F_x,\; Q_d""", "Discrete-time \\(6\\times 6\\) error transition Jacobian and process-noise covariance (from Chapter 3 Allan ARW)."),
        NotationItem("""H,\; R_{\text{meas}},\; K""", "Measurement Jacobian, sensor noise covariance, and \\(6\\times 3\\) Kalman gain."),
        NotationItem("""k_P,\; k_I""", "Proportional and integral gains of Mahony's nonlinear complementary filter on \\(SO(3)\\).")
    ),
    blocks = listOf(
        // 5.1
        TextbookBlock.Heading("5.1", "Mahony's Nonlinear Complementary Filter on SO(3)"),
        TextbookBlock.Prose(
            """Chapter 4 left us with a clean physical duality: **gyroscope integration** is razor-smooth at high frequencies but drifts slowly over time, while **gravity & magnetic vector alignment** never drifts long-term but gets corrupted during shakes and magnetic disturbances.

In flat 1D signals, you fuse a high-pass and low-pass sensor with a linear complementary filter. On the curved manifold \(SO(3)\), Robert Mahony (2008) generalized this into an extraordinarily clean **nonlinear PI observer** that runs in microseconds:"""
        ),
        TextbookBlock.Equation(
            latex = """\mathbf{e} = w_a \left(\hat{\mathbf{b}}_a \times \hat{R}^\top \hat{\mathbf{r}}_a\right) + w_m \left(\hat{\mathbf{b}}_m \times \hat{R}^\top \hat{\mathbf{r}}_m\right)""",
            caption = "Body-frame vector alignment error: zero when predicted vectors R̂ᵀ r̂ match measured vectors b̂."
        ),
        TextbookBlock.Equation(
            latex = """\hat{\mathbf{b}}_{g,k+1} = \hat{\mathbf{b}}_{g,k} - k_I\,\mathbf{e}\,\Delta t, \qquad \hat{R}_{k+1} = \hat{R}_k\,\mathrm{Exp}\!\left((\tilde{\boldsymbol{\omega}}_k - \hat{\mathbf{b}}_{g,k} + k_P\,\mathbf{e})\,\Delta t\right)""",
            caption = """Mahony PI update on \(SO(3)\): \(k_P\) gently pulls attitude back toward gravity & north; \(k_I\) estimates and cancels persistent gyro bias online."""
        ),
        TextbookBlock.Derivation(
            title = """Why the Cross Product \(\hat{\mathbf{b}} \times (\hat{R}^\top \hat{\mathbf{r}})\) Drives Error to Zero on \(SO(3)\)""",
            steps = listOf(
                DerivationStep(
                    prose = """Let the true orientation differ from our estimate by a small right-perturbation \(R_{\text{true}} = \hat{R}\exp([\delta\boldsymbol{\theta}]_\times)\). Then the ideal body measurement \(\hat{\mathbf{b}} = R_{\text{true}}^\top \hat{\mathbf{r}}\) relates to our prediction \(\hat{\mathbf{v}} = \hat{R}^\top \hat{\mathbf{r}}\) by:""",
                    equationLatex = """\hat{\mathbf{b}} = \exp(-[\delta\boldsymbol{\theta}]_\times)\,\hat{\mathbf{v}} \approx \hat{\mathbf{v}} - \delta\boldsymbol{\theta} \times \hat{\mathbf{v}}"""
                ),
                DerivationStep(
                    prose = """Take the cross product \(\mathbf{e} = \hat{\mathbf{b}} \times \hat{\mathbf{v}}\) and apply the vector triple product \((\delta\boldsymbol{\theta} \times \hat{\mathbf{v}}) \times \hat{\mathbf{v}} = (\hat{\mathbf{v}}^\top \delta\boldsymbol{\theta})\hat{\mathbf{v}} - \|\hat{\mathbf{v}}\|^2 \delta\boldsymbol{\theta}\):""",
                    equationLatex = """\mathbf{e} = \hat{\mathbf{b}} \times \hat{\mathbf{v}} \approx -(\delta\boldsymbol{\theta} \times \hat{\mathbf{v}}) \times \hat{\mathbf{v}} = \left(I - \hat{\mathbf{v}}\hat{\mathbf{v}}^\top\right)\delta\boldsymbol{\theta}"""
                ),
                DerivationStep(
                    prose = """That projection matrix \((I - \hat{\mathbf{v}}\hat{\mathbf{v}}^\top)\) is literally the exact component of the attitude error \(\delta\boldsymbol{\theta}\) **perpendicular to \(\hat{\mathbf{v}}\)**—pointing directly along the axis that rotates \(\hat{R}\) toward \(R_{\text{true}}\)! Injecting \(+k_P \mathbf{e}\) into the gyro rate exponentially damps \(\delta\boldsymbol{\theta} \to \mathbf{0}\), while integrating \(-k_I \mathbf{e}\,\Delta t\) absorbs any constant gyro bias \(\mathbf{b}_g\)."""
                )
            )
        ),

        // 5.2
        TextbookBlock.Heading("5.2", "The Error-State EKF (ES-EKF): Filtering in the Tangent Space"),
        TextbookBlock.Prose(
            """Mahony's filter uses fixed hand-tuned gains \((k_P, k_I)\) and does not track how **uncertain** each axis is. What if we want **statistically optimal, time-varying gains** that automatically adapt to our sensor noise parameters \((Q, R)\) from Chapter 3 and quantify uncertainty along every axis?

Trying to run a standard EKF directly on a \(3\times 3\) rotation matrix (9 redundant entries) or Euler angles (gimbal lock!) fails immediately. Instead, modern robotics uses the **Error-State Extended Kalman Filter (ES-EKF)** (Joan Solà):
• **Nominal state** \((\hat{R}_{WB}, \hat{\mathbf{b}}_g) \in SO(3) \times \mathbb{R}^3\): carries the large, nonlinear rotation cleanly on the manifold.
• **Error state** \(\delta\mathbf{x} = [\delta\boldsymbol{\theta};\; \delta\mathbf{b}_g] \in \mathbb{R}^6\): lives in the **flat 6D tangent space** around the nominal state! Because the error is always small and centered at zero, linearizations are extraordinarily accurate, the \(6\times 6\) covariance \(P\) has minimal dimension (zero singularities!), and every standard Kalman equation applies directly."""
        ),
        TextbookBlock.Equation(
            latex = """R_{\text{true}} = \hat{R}_{WB} \boxplus \delta\boldsymbol{\theta} = \hat{R}_{WB}\exp([\delta\boldsymbol{\theta}]_\times), \qquad \mathbf{b}_{g,\text{true}} = \hat{\mathbf{b}}_g + \delta\mathbf{b}_g""",
            caption = "Right-perturbation composition linking the true state, nominal manifold estimate, and small Euclidean error state."
        ),

        // 5.3
        TextbookBlock.Heading("5.3", "Prediction, Vector Update & Manifold Reset"),
        TextbookBlock.Prose(
            """Every gyroscope sample triggers a **Prediction** step propagating the nominal state on \(SO(3)\) and growing the \(6\times 6\) error covariance \(P\) according to your IMU's Chapter 3 Allan white-noise density (\(\sigma_g \equiv N\), ARW) and bias rate-random-walk density (\(\sigma_{bg} \equiv K\), RRW):"""
        ),
        TextbookBlock.Equation(
            latex = """F_x = \begin{bmatrix} \exp(-[\hat{\boldsymbol{\omega}}]_\times \Delta t) & -J_r(\hat{\boldsymbol{\omega}}\Delta t)\,\Delta t \\ \mathbf{0} & I_3 \end{bmatrix}, \qquad P \leftarrow F_x P F_x^\top + \begin{bmatrix} \sigma_g^2 \Delta t\,I_3 & \mathbf{0} \\ \mathbf{0} & \sigma_{bg}^2 \Delta t\,I_3 \end{bmatrix}""",
            caption = """Exact ES-EKF prediction step on \(SO(3)\): attitude errors rotate with the body frame and couple to gyro bias through Chapter 2's right Jacobian \(-J_r(\hat{\boldsymbol{\omega}}\Delta t)\,\Delta t\)."""
        ),
        TextbookBlock.Derivation(
            title = """Deriving the Error-State Dynamics \(\delta\dot{\boldsymbol{\theta}} = -[\boldsymbol{\omega}]_\times \delta\boldsymbol{\theta} - \delta\mathbf{b}_g - \boldsymbol{\eta}_g\)""",
            steps = listOf(
                DerivationStep(
                    prose = """Differentiate \(R_{\text{true}} = \hat{R}\exp([\delta\boldsymbol{\theta}]_\times) \approx \hat{R}(I + [\delta\boldsymbol{\theta}]_\times)\) with respect to time:""",
                    equationLatex = """\dot{R}_{\text{true}} = R_{\text{true}}[\boldsymbol{\omega}_{\text{true}}]_\times \approx \dot{\hat{R}}(I + [\delta\boldsymbol{\theta}]_\times) + \hat{R}[\delta\dot{\boldsymbol{\theta}}]_\times"""
                ),
                DerivationStep(
                    prose = """Substitute \(\dot{\hat{R}} = \hat{R}[\hat{\boldsymbol{\omega}}]_\times\) and \(\boldsymbol{\omega}_{\text{true}} = \hat{\boldsymbol{\omega}} - \delta\mathbf{b}_g - \boldsymbol{\eta}_g\), cancel \(\hat{R}\) on the left, and drop second-order small products:""",
                    equationLatex = """[\delta\dot{\boldsymbol{\theta}}]_\times = [\delta\boldsymbol{\theta}]_\times[\hat{\boldsymbol{\omega}}]_\times - [\hat{\boldsymbol{\omega}}]_\times[\delta\boldsymbol{\theta}]_\times - [\delta\mathbf{b}_g + \boldsymbol{\eta}_g]_\times"""
                ),
                DerivationStep(
                    prose = """Recall our Lie-bracket identity from Chapter 2 (\([[\mathbf{a}]_\times, [\mathbf{b}]_\times] = [\mathbf{a}\times\mathbf{b}]_\times\))! That commutator collapses immediately to \([-\hat{\boldsymbol{\omega}} \times \delta\boldsymbol{\theta}]_\times = [-[\hat{\boldsymbol{\omega}}]_\times \delta\boldsymbol{\theta}]_\times\), yielding the clean linear ODE:""",
                    equationLatex = """\delta\dot{\boldsymbol{\theta}} = -[\hat{\boldsymbol{\omega}}]_\times \delta\boldsymbol{\theta} - \delta\mathbf{b}_g - \boldsymbol{\eta}_g, \qquad \delta\dot{\mathbf{b}}_g = \boldsymbol{\eta}_{bg}"""
                ),
                DerivationStep(
                    prose = """Integrating over \(\Delta t\) for constant \(\hat{\boldsymbol{\omega}}\) gives the exact discrete transition matrix \(F_x\) above: the rotation block \(\exp(-[\hat{\boldsymbol{\omega}}]_\times \Delta t) = \Delta R^\top\) rotates the error into the new body frame, and the bias coupling block \(-\Delta t\,J_r(\hat{\boldsymbol{\omega}}\Delta t)\) comes directly from Chapter 2's right Jacobian identity \(\exp(-\hat{\boldsymbol{\omega}}\Delta t)\exp((\hat{\boldsymbol{\omega}} - \delta\mathbf{b}_g)\Delta t) \approx \exp(-J_r(\hat{\boldsymbol{\omega}}\Delta t)\Delta t\,\delta\mathbf{b}_g)\) (which reduces to \(-I_3\Delta t\) at first order, Solà 2017 Eq. 269)."""
                )
            )
        ),
        TextbookBlock.Prose(
            """Whenever an accelerometer or magnetometer measurement \(\mathbf{z} \in \mathbb{R}^3\) arrives (and passes our linear-acceleration shock gate \(|\|\mathbf{f}_B\| - g| \le 1.8\text{ m/s}^2\)), we compute the innovation \(\mathbf{y} = \mathbf{z} - \hat{R}^\top \hat{\mathbf{r}}\), apply the Kalman update, **inject** \(\delta\hat{\boldsymbol{\theta}}\) onto \(SO(3)\), and reset the error state back to zero. Note that we also decimate accelerometer updates to a steady 50 Hz (or scale \(R_{\text{meas}} \propto 1/\Delta t_a\)) so steady-state filter bandwidth matches across 50 Hz and 400 Hz phones:"""
        ),
        TextbookBlock.Equation(
            latex = """H = \begin{bmatrix} [\hat{\mathbf{v}}]_\times & \mathbf{0}_{3\times 3} \end{bmatrix}, \qquad K = P H^\top (H P H^\top + R_{\text{meas}})^{-1}, \qquad \hat{R} \leftarrow \hat{R} \boxplus \delta\hat{\boldsymbol{\theta}}""",
            caption = """ES-EKF vector measurement update and manifold injection. Notice how off-diagonal cross-covariance \(P_{\theta b}\) updates gyro bias even though \(H\) has zeros in the bias block!"""
        ),
        TextbookBlock.Derivation(
            title = """Deriving \(H = \begin{bmatrix}[\hat{\mathbf{v}}]_\times & \mathbf{0}\end{bmatrix}\), Joseph Covariance Update & ES-EKF Reset""",
            steps = listOf(
                DerivationStep(
                    prose = """Linearize the unit-vector measurement model \(h(\hat{R}\boxplus\delta\boldsymbol{\theta}) = \exp(-[\delta\boldsymbol{\theta}]_\times)\hat{R}^\top \hat{\mathbf{r}}\) around \(\delta\boldsymbol{\theta} = \mathbf{0}\), letting \(\hat{\mathbf{v}} = \hat{R}^\top \hat{\mathbf{r}}\):""",
                    equationLatex = """h(\hat{R}\boxplus\delta\boldsymbol{\theta}) \approx (I - [\delta\boldsymbol{\theta}]_\times)\hat{\mathbf{v}} = \hat{\mathbf{v}} - \delta\boldsymbol{\theta} \times \hat{\mathbf{v}} = \hat{\mathbf{v}} + [\hat{\mathbf{v}}]_\times \delta\boldsymbol{\theta}"""
                ),
                DerivationStep(
                    prose = """Reading off the Jacobian with respect to \(\delta\mathbf{x} = [\delta\boldsymbol{\theta};\; \delta\mathbf{b}_g]\) gives \(H = \begin{bmatrix} [\hat{\mathbf{v}}]_\times & \mathbf{0}_{3\times 3} \end{bmatrix}\). After computing \(K = P H^\top (H P H^\top + R_{\text{meas}})^{-1}\) and \(\delta\hat{\mathbf{x}} = K(\mathbf{z} - \hat{\mathbf{v}})\), we update \(P\) with the numerically stable **Joseph form** (guaranteed symmetric positive definite):""",
                    equationLatex = """P \leftarrow (I - KH)P(I - KH)^\top + K R_{\text{meas}} K^\top"""
                ),
                DerivationStep(
                    prose = """Finally, we inject \(\delta\hat{\boldsymbol{\theta}}\) into the nominal state (\(\hat{R}^+ = \hat{R}\exp([\delta\hat{\boldsymbol{\theta}}]_\times)\), \(\hat{\mathbf{b}}_g^+ = \hat{\mathbf{b}}_g + \delta\hat{\mathbf{b}}_g\)) and transport the covariance to the new tangent origin. Equating \(\hat{R}\exp([\delta\hat{\boldsymbol{\theta}} + \boldsymbol{\epsilon}]_\times) = \hat{R}^+\exp([\delta\boldsymbol{\theta}^+]_\times)\) directly invokes Chapter 2's right Jacobian: \(\delta\boldsymbol{\theta}^+ = J_r(\delta\hat{\boldsymbol{\theta}})\,\boldsymbol{\epsilon} + O(\|\boldsymbol{\epsilon}\|^2)\), yielding our live exact reset \(P \leftarrow G P G^\top\) with:""",
                    equationLatex = """G = \mathrm{diag}\!\left(J_r(\delta\hat{\boldsymbol{\theta}}),\; I_3\right) = \mathrm{diag}\!\left(I_3 - \tfrac{1}{2}[\delta\hat{\boldsymbol{\theta}}]_\times + O(\|\delta\hat{\boldsymbol{\theta}}\|^2),\; I_3\right)"""
                )
            )
        ),
        TextbookBlock.Diagram(
            svg = """
                <svg viewBox="0 0 600 235" xmlns="http://www.w3.org/2000/svg" font-family="-apple-system, Roboto, sans-serif">
                  <defs>
                    <marker id="c5-ac" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="6" markerHeight="6" orient="auto-start-reverse"><path d="M 0 1 L 10 5 L 0 9 z" fill="#38BDF8"/></marker>
                    <marker id="c5-aa" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="6" markerHeight="6" orient="auto-start-reverse"><path d="M 0 1 L 10 5 L 0 9 z" fill="#FBBF24"/></marker>
                    <marker id="c5-ag" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="6" markerHeight="6" orient="auto-start-reverse"><path d="M 0 1 L 10 5 L 0 9 z" fill="#22C55E"/></marker>
                    <marker id="c5-am" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="6" markerHeight="6" orient="auto-start-reverse"><path d="M 0 1 L 10 5 L 0 9 z" fill="#C084FC"/></marker>
                  </defs>
                  <rect x="0" y="0" width="600" height="235" rx="10" fill="#0B101B"/>
                  <text x="16" y="24" fill="#38BDF8" font-size="11" font-weight="700" letter-spacing="0.8">6-DOF ES-EKF CLOSED LOOP ON SO(3) × ℝ³</text>
                  <!-- Step 1: Predict -->
                  <rect x="16" y="40" width="166" height="84" rx="8" fill="#131B2E" stroke="#22D3EE" stroke-width="1.6"/>
                  <text x="26" y="57" fill="#22D3EE" font-size="10.5" font-weight="700">1. PREDICT (400 Hz Gyro)</text>
                  <text x="26" y="74" fill="#F8FAFC" font-size="10.5">R̂ ← R̂ Exp((ω̃ − b̂)Δt)</text>
                  <text x="26" y="90" fill="#CBD5E1" font-size="10">F_x = [ΔRᵀ, −J_r(ωΔt)Δt]</text>
                  <text x="26" y="106" fill="#94A3B8" font-size="10">P ← F_x P F_xᵀ + Q_d</text>
                  <!-- Arrow 1 -> 2 -->
                  <line x1="182" y1="82" x2="214" y2="82" stroke="#38BDF8" stroke-width="2" marker-end="url(#c5-ac)"/>
                  <!-- Step 2: Update -->
                  <rect x="218" y="40" width="174" height="84" rx="8" fill="#131B2E" stroke="#FBBF24" stroke-width="1.6"/>
                  <text x="228" y="57" fill="#FBBF24" font-size="10.5" font-weight="700">2. UPDATE (50 Hz Acc / Mag)</text>
                  <text x="228" y="74" fill="#F8FAFC" font-size="10.5">y = z − R̂ᵀ r̂  (or yaw 1D)</text>
                  <text x="228" y="90" fill="#CBD5E1" font-size="10">K = PHᵀ(HPHᵀ + R)⁻¹</text>
                  <text x="228" y="106" fill="#94A3B8" font-size="10">δx̂ = K y, Joseph P⁺</text>
                  <!-- Arrow 2 -> 3 -->
                  <line x1="392" y1="82" x2="424" y2="82" stroke="#FBBF24" stroke-width="2" marker-end="url(#c5-aa)"/>
                  <!-- Step 3: Inject -->
                  <rect x="428" y="40" width="156" height="84" rx="8" fill="#131B2E" stroke="#22C55E" stroke-width="1.6"/>
                  <text x="438" y="57" fill="#22C55E" font-size="10.5" font-weight="700">3. MANIFOLD INJECT</text>
                  <text x="438" y="76" fill="#F8FAFC" font-size="10.5">R̂ ← R̂ ⊞ δθ̂</text>
                  <text x="438" y="93" fill="#CBD5E1" font-size="10.5">b̂_g ← b̂_g + δb̂_g</text>
                  <text x="438" y="110" fill="#94A3B8" font-size="9.5">Nominal carries large angle</text>
                  <!-- Step 4: Reset (bottom center-right) -->
                  <path d="M 506 124 L 506 168 L 418 168" fill="none" stroke="#22C55E" stroke-width="2" marker-end="url(#c5-ag)"/>
                  <rect x="208" y="144" width="206" height="62" rx="8" fill="#131B2E" stroke="#C084FC" stroke-width="1.6"/>
                  <text x="218" y="162" fill="#C084FC" font-size="10.5" font-weight="700">4. EXACT TANGENT RESET</text>
                  <text x="218" y="179" fill="#F8FAFC" font-size="10.5">δx̂ ← 0,   G = diag(J_r(δθ̂), I₃)</text>
                  <text x="218" y="195" fill="#CBD5E1" font-size="10">P ← G P⁺ Gᵀ  (re-centered at 0)</text>
                  <!-- Feedback loop back to Predict -->
                  <path d="M 208 175 L 99 175 L 99 128" fill="none" stroke="#C084FC" stroke-width="2" marker-end="url(#c5-am)"/>
                  <text x="22" y="222" fill="#94A3B8" font-size="10">Wahba SVD initializes R̂₀ outside the 180° saddle • Shock gate rejects |‖f‖ − g| &gt; 1.8 m/s²</text>
                </svg>
            """.trimIndent(),
            caption = """Closed-loop 6-DOF Error-State EKF architecture: nominal attitude evolves on \(SO(3)\) while the minimal 6D error state \(\delta\mathbf{x}\) stays centered at zero via exact \(J_r\) propagation and tangent reset."""
        ),
        TextbookBlock.Callout(
            kind = CalloutKind.INTUITION,
            title = """From SO(3) to Unit Quaternions S³ (Solà 2017 vs. 2018)""",
            body = """Our live filter stores the nominal attitude as a matrix \(\hat{R} \in SO(3)\) (Solà 2018, *Micro Lie Theory*), whereas many flight controllers store a Hamilton unit quaternion \(\hat{\mathbf{q}} \in S^3\) (Solà 2017, *Quaternion Kinematics for the ES-EKF*). Because \(S^3\) and \(SO(3)\) share the exact same Lie algebra \(\mathfrak{so}(3) \cong \mathbb{R}^3\), the entire 6D error state \(\delta\mathbf{x} = [\delta\boldsymbol{\theta};\; \delta\mathbf{b}_g]\), transition matrix \(F_x\), measurement Jacobian \(H\), and reset matrix \(G = \mathrm{diag}(J_r(\delta\hat{\boldsymbol{\theta}}), I_3)\) are **100% identical**—only the nominal injection switches from \(\hat{R}\exp([\delta\hat{\boldsymbol{\theta}}]_\times)\) to \(\hat{\mathbf{q}} \otimes \mathrm{Exp}_{S^3}(\delta\hat{\boldsymbol{\theta}})\)!"""
        ),
        TextbookBlock.Callout(
            kind = CalloutKind.HARDWARE,
            title = "The 180° Topological Saddle — Why Wahba Runs First",
            body = """No continuous vector-feedback observer on \(SO(3)\) can be *globally* asymptotically stable (Bhat & Bernstein, 2000): because \(SO(3)\) is compact and topologically non-contractible, any smooth potential has unstable equilibria at \(180^\circ\) antipodal errors (where \(\hat{\mathbf{b}} \times \hat{\mathbf{v}} = \mathbf{0}\) even though the vectors point opposite!). Initializing both Mahony and the ES-EKF from Chapter 4's closed-form **Wahba SVD** jumps straight into the local basin of attraction before filtering begins."""
        ),
        TextbookBlock.LabCheckpoint(
            title = "Pit Our ES-EKF Against Mahony, Pure Gyro, Wahba & Android OS",
            prompt = """Open the **Filter Arena** lab! Compare our from-scratch **6-DOF ES-EKF** side-by-side (or overlaid) against **Mahony**, **Pure Gyro**, **Static Wahba**, and Android's built-in **`TYPE_ROTATION_VECTOR`**. Then tap **Inject +0.15 rad/s Synthetic Bias** and watch the ES-EKF's live bias estimator \(\hat{\mathbf{b}}_g\) hunt down and cancel the injected bias automatically within seconds!""",
            buttonLabel = "Launch Filter Arena Lab",
            targetLabKey = "arena"
        ),

        // 5.4
        TextbookBlock.Heading("5.4", "Observability on SO(3): Why Yaw Uncertainty Fans Out Without a Magnetometer"),
        TextbookBlock.Prose(
            """One of the deepest concepts in graduate state estimation is **observability**: given our sensors, which directions of the state error can the filter actually *see* and shrink, and which directions are mathematically invisible?

Transport the ES-EKF's local body tangent covariance into the global world ENU frame via the **Adjoint map** \(\mathrm{Ad}(\hat{R}_{WB}) = \hat{R}_{WB}\): \(P_{\theta\theta, W} = \mathrm{Ad}(\hat{R}_{WB}) P_{\theta\theta} \mathrm{Ad}(\hat{R}_{WB})^\top = \hat{R}_{WB} P_{\theta\theta} \hat{R}_{WB}^\top\). Its diagonal square roots give the live 1-sigma **East-tilt**, **North-tilt**, and **Yaw** uncertainties (which coincide with body Roll and Pitch when the phone faces North)."""
        ),
        TextbookBlock.Derivation(
            title = "Proving Yaw Lies in the Nullspace of Gravity-Only Updates",
            steps = listOf(
                DerivationStep(
                    prose = """With accelerometer updates only (\(\hat{\mathbf{r}}_a = [0, 0, 1]^\top\)), the measurement Jacobian is \(H_a = [[\hat{\mathbf{v}}_a]_\times,\; \mathbf{0}]\) where \(\hat{\mathbf{v}}_a = \hat{R}^\top \hat{\mathbf{r}}_a\). Apply \(H_a\) to an attitude perturbation aligned with the vertical axis, \(\delta\boldsymbol{\theta} = \alpha\,\hat{\mathbf{v}}_a\):""",
                    equationLatex = """H_a \begin{bmatrix} \alpha\,\hat{\mathbf{v}}_a \\ \mathbf{0} \end{bmatrix} = [\hat{\mathbf{v}}_a]_\times (\alpha\,\hat{\mathbf{v}}_a) = \alpha\,(\hat{\mathbf{v}}_a \times \hat{\mathbf{v}}_a) = \mathbf{0}"""
                ),
                DerivationStep(
                    prose = """Because \(\alpha\hat{\mathbf{v}}_a\) lies in the **nullspace** of \(H_a\), gravity innovations carry **identically zero information** about yaw—and by the same coupling, vertical gyro bias \(\delta b_{g,z}\) is also unobservable! During prediction, \(P_{\text{yaw,yaw}}\) therefore grows unboundedly from both gyro white noise (\(\sigma_g^2 t\)) and unobservable bias uncertainty (\(P_{b_z,0} t^2 + \tfrac{1}{3}\sigma_{bg}^2 t^3\)), whereas East/North tilt (perpendicular to \(\hat{\mathbf{v}}_a\)) stays tightly bounded!"""
                ),
                DerivationStep(
                    prose = """Adding the magnetometer provides a second non-collinear axis \(\hat{\mathbf{v}}_m\), whose nullspace \(\mathrm{span}(\hat{\mathbf{v}}_m)\) intersects \(\mathrm{span}(\hat{\mathbf{v}}_a)\) only at \(\{\mathbf{0}\}\)—restoring full 3D attitude observability and shrinking all three uncertainty axes simultaneously! In production drones, a **Yaw-Only (Tilt-Decoupled)** scalar update \(y = \operatorname{atan2}(m_{W,x}, m_{W,y})\), \(H_{\text{yaw}} = [(\hat{R}^\top \mathbf{e}_z)^\top,\; \mathbf{0}]\) restores yaw observability without ever letting ferromagnetic dip anomalies corrupt Roll/Pitch."""
                )
            )
        ),
        TextbookBlock.LabCheckpoint(
            title = "Watch 3σ Covariance Cones & Yaw Unobservability Live in 3D",
            prompt = """Open the **Q/R & Cov** lab!
• **Experiment A (Observability):** Lay your phone **flat (screen facing up)** and watch the glowing \(3\sigma\) ellipses around the phone's **Body +Z (emerald, pointing up)** and **Body +Y (amber, pointing horizontally)** axes. Toggle **Magnetometer OFF** — watch the emerald +Z ring stay tiny while **Yaw \(3\sigma\)** grows steadily and the amber +Y ring stretches horizontally into a wide arc! Flip Magnetometer back **ON** and watch it snap shut instantly.
• **Experiment B (Tilt-Decoupled Mag):** Bring a laptop or magnet near the phone and toggle **Yaw-Only Mag** ON vs. OFF—watch how full-3D magnetic updates tilt Roll/Pitch, whereas Yaw-Only keeps tilt locked solely to gravity!
• **Experiment C (Q/R Tradeoff):** Slide **Process Noise Q** and **Meas Noise R** to see uncertainty swell/shrink and test **Accel Shock Gate ON vs. OFF** while shaking your phone!""",
            buttonLabel = "Launch Q/R & Observability Lab",
            targetLabKey = "cov_lab"
        ),
        TextbookBlock.Callout(
            kind = CalloutKind.KEY_TAKEAWAY,
            title = "Track 1 Complete — Ready for Track 2 (Camera2 & Projective Geometry!)",
            body = """Congratulations! Across Chapters 1–5 you have built a complete, from-scratch inertial & magnetic state estimation stack on \(SO(3)\)—from MEMS physics, Rodrigues' formula, and BCH coning to Allan variance, 3D ellipsoid calibration, Wahba SVD, and a 6-DOF Error-State EKF. In **Track 2**, we add your phone's **Camera2** sensor and extend our manifold math to \(SE(3)\), pinhole projection, homographies, calibration, epipolar geometry, and Visual-Inertial fusion!"""
        )
    ),
    selfChecks = listOf(
        SelfCheckQuestion(
            question = """In the ES-EKF measurement Jacobian \(H = [[\hat{\mathbf{v}}]_\times,\; \mathbf{0}_{3\times 3}]\), the gyro-bias columns are identically zero. How is the filter still able to estimate and cancel gyro bias \(\hat{\mathbf{b}}_g\) online?""",
            answer = """Through the **off-diagonal cross-covariance block** \(P_{\theta b}\) created during the prediction step! Because \(F_x\) contains \(-I_3\Delta t\) in its upper-right block, every prediction step correlates attitude error \(\delta\boldsymbol{\theta}\) with bias error \(\delta\mathbf{b}_g\). When a gravity/mag update observes a growing attitude error \(\mathbf{y}\), the Kalman gain \(K_b = P_{b\theta} H_\theta^\top S^{-1}\) attributes the persistent drift directly to \(\delta\hat{\mathbf{b}}_g\)!"""
        ),
        SelfCheckQuestion(
            question = """What happens if you set measurement noise \(R_{\text{meas}}\) very small (over-trusting the accelerometer) while shaking the phone with Accel Shock Gate turned OFF?""",
            answer = """The Kalman gain \(K = PH^\top(HPH^\top + R)^{-1}\) becomes large, causing the filter to blindly trust the acceleration-corrupted specific force \(\mathbf{f}_B\) as "up." Your ES-EKF essentially degenerates back into Chapter 4's jittery Static Wahba estimator—and its reported covariance \(P\) becomes dangerously **overconfident** (inconsistent)!"""
        ),
        SelfCheckQuestion(
            question = """Why does our ES-EKF use the Joseph form \(P \leftarrow (I - KH)P(I - KH)^\top + K R K^\top\) instead of the shorter textbook formula \(P \leftarrow (I - KH)P\)?""",
            answer = """In floating-point arithmetic, subtracting two nearly equal matrices in \((I - KH)P\) can easily lose symmetry or produce tiny negative eigenvalues, causing the filter to diverge or crash. The Joseph form is a **sum of two symmetric positive-semidefinite quadratic forms**, guaranteeing \(P = P^\top \succeq 0\) even under aggressive updates!"""
        )
    )
)
