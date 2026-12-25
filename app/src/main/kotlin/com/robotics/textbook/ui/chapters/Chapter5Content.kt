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
            latex = """F_x = \begin{bmatrix} \exp(-[\boldsymbol{\omega}]_\times \Delta t) & -I_3\,\Delta t \\ \mathbf{0} & I_3 \end{bmatrix}, \qquad P \leftarrow F_x P F_x^\top + \begin{bmatrix} \sigma_g^2 \Delta t\,I_3 & \mathbf{0} \\ \mathbf{0} & \sigma_{bg}^2 \Delta t\,I_3 \end{bmatrix}""",
            caption = """ES-EKF prediction step: attitude errors rotate with the body frame and accumulate gyro bias errors \(-\delta\mathbf{b}_g\,\Delta t\)."""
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
                    prose = """Integrating over \(\Delta t\) for constant \(\hat{\boldsymbol{\omega}}\) gives the discrete transition matrix \(F_x\) above: the rotation block \(\exp(-[\hat{\boldsymbol{\omega}}]_\times \Delta t) = \Delta R^\top\) is exact (rotating the error vector into the new body frame), while \(-I_3\Delta t\) is the standard first-order truncation (Solà 2017 Eq. 269) of the exact integral \(-\Delta t\,J_r(\hat{\boldsymbol{\omega}}\Delta t)\)."""
                )
            )
        ),
        TextbookBlock.Prose(
            """Whenever an accelerometer or magnetometer measurement \(\mathbf{z} \in \mathbb{R}^3\) arrives (and passes our linear-acceleration shock gate \(|\|\mathbf{f}_B\| - g| \le 1.8\text{ m/s}^2\)), we compute the innovation \(\mathbf{y} = \mathbf{z} - \hat{R}^\top \hat{\mathbf{r}}\), apply the Kalman update, **inject** \(\delta\hat{\boldsymbol{\theta}}\) onto \(SO(3)\), and reset the error state back to zero:"""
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
                    prose = """Finally, we inject \(\delta\hat{\boldsymbol{\theta}}\) into the nominal state (\(\hat{R}^+ = \hat{R}\exp([\delta\hat{\boldsymbol{\theta}}]_\times)\), \(\hat{\mathbf{b}}_g^+ = \hat{\mathbf{b}}_g + \delta\hat{\mathbf{b}}_g\)) and transport the covariance to the new tangent origin. Equating \(\hat{R}\exp([\delta\hat{\boldsymbol{\theta}} + \boldsymbol{\epsilon}]_\times) = \hat{R}^+\exp([\delta\boldsymbol{\theta}^+]_\times)\) directly invokes Chapter 2's right Jacobian: \(\delta\boldsymbol{\theta}^+ \approx J_r(\delta\hat{\boldsymbol{\theta}})\,\boldsymbol{\epsilon} \approx (I - \tfrac{1}{2}[\delta\hat{\boldsymbol{\theta}}]_\times)\,\boldsymbol{\epsilon}\), yielding \(P \leftarrow G P G^\top\) with:""",
                    equationLatex = """G = \mathrm{diag}\!\left(J_r(\delta\hat{\boldsymbol{\theta}}),\; I_3\right) \approx \mathrm{diag}\!\left(I_3 - \tfrac{1}{2}[\delta\hat{\boldsymbol{\theta}}]_\times,\; I_3\right)"""
                )
            )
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
                    prose = """Adding the magnetometer provides a second non-collinear axis \(\hat{\mathbf{v}}_m\), whose nullspace \(\mathrm{span}(\hat{\mathbf{v}}_m)\) intersects \(\mathrm{span}(\hat{\mathbf{v}}_a)\) only at \(\{\mathbf{0}\}\)—restoring full 3D attitude observability and shrinking all three uncertainty axes simultaneously!"""
                )
            )
        ),
        TextbookBlock.LabCheckpoint(
            title = "Watch 3σ Covariance Cones & Yaw Unobservability Live in 3D",
            prompt = """Open the **Q/R & Cov** lab!
• **Experiment A (Observability):** Lay your phone **flat (screen facing up)** and watch the glowing \(3\sigma\) ellipses around the phone's **Body +Z (emerald, pointing up)** and **Body +Y (amber, pointing horizontally)** axes. Toggle **Magnetometer OFF** — watch the emerald +Z ring stay tiny while **Yaw \(3\sigma\)** grows steadily and the amber +Y ring stretches horizontally into a wide arc! Flip Magnetometer back **ON** and watch it snap shut instantly.
• **Experiment B (Q/R Tradeoff):** Slide **Process Noise Q** and **Meas Noise R** to see uncertainty swell/shrink and test **Accel Shock Gate ON vs. OFF** while shaking your phone!""",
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
