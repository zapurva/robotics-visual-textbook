package com.robotics.textbook.ui.chapters

import com.robotics.textbook.ui.components.CalloutKind
import com.robotics.textbook.ui.components.DerivationStep
import com.robotics.textbook.ui.components.NotationItem
import com.robotics.textbook.ui.components.SelfCheckQuestion
import com.robotics.textbook.ui.components.TextbookBlock
import com.robotics.textbook.ui.components.TextbookChapter

val CHAPTER_3_TEXTBOOK = TextbookChapter(
    number = 3,
    title = "Sensor Noise, Bias & Calibration",
    subtitle = "Why real MEMS sensors drift and warp—modeling stochastic noise via Allan variance, separating O(t) bias drift from O(√t) random walk, and solving 3D magnetometer hard/soft-iron ellipsoid calibration.",
    prerequisites = "Chapters 1–2 (sensor frames, SO(3) integration), probability (variance, white noise), and symmetric eigendecomposition.",
    notation = listOf(
        NotationItem("""\tilde{\boldsymbol{\omega}}_B,\; \tilde{\mathbf{B}}_B""", "Raw **uncalibrated** gyroscope and magnetometer measurements."),
        NotationItem("""\mathbf{b}_g(t)""", "Slowly varying **gyroscope bias** (zero-rate offset, \\(\\text{rad/s}\\))."),
        NotationItem("""\boldsymbol{\eta}_g(t),\; N""", "Continuous white rate noise and **Angle Random Walk (ARW)** density (\\(\\text{rad}/\\sqrt{\\text{s}}\\))."),
        NotationItem("""\sigma_A(\tau)""", "**Overlapping Allan deviation** at averaging cluster time \\(\\tau\\)."),
        NotationItem("""B""", "**Bias instability**—the minimum floor of the Allan deviation curve divided by \\(0.664\\)."),
        NotationItem("""\mathbf{b}_{\text{hard}},\; \mathbf{S}_{\text{soft}}""", "Magnetometer **hard-iron offset** (\\(\\mu\\text{T}\\)) and **soft-iron distortion** matrix."),
        NotationItem("""A_{\text{soft}} = B_0(\tilde{Q}/\kappa)^{1/2}""", "Symmetric positive-definite soft-iron **calibration matrix** mapping the ellipsoid back onto a sphere.")
    ),
    blocks = listOf(
        // 3.1
        TextbookBlock.Heading("3.1", "Anatomy of a Real MEMS Sensor: Deterministic vs. Stochastic Errors"),
        TextbookBlock.Prose(
            """In Chapters 1 and 2 we treated our smartphone IMU and magnetometer as nearly ideal instruments. In real robotics, **every estimation algorithm is fundamentally a battle against sensor error**—and you cannot design a Kalman filter (Chapter 5) without first knowing *how* your sensors lie.

Sensor errors split cleanly into two families:
• **Deterministic errors** (repeatable offsets, scale factors, cross-axis misalignment, hard/soft-iron magnetic distortion). Once identified by calibration, they can be subtracted or inverted algebraically.
• **Stochastic noise** (thermal white noise, flicker \(1/f\) bias instability, random walk). These cannot be subtracted—they must be characterized statistically so an estimator knows how much to *trust* each sensor (its covariance matrices \(Q\) and \(R\))."""
        ),
        TextbookBlock.Equation(
            latex = """\tilde{\boldsymbol{\omega}}_B(t) = \boldsymbol{\omega}_B(t) + \mathbf{b}_g(t) + \boldsymbol{\eta}_g(t), \qquad \dot{\mathbf{b}}_g(t) = \boldsymbol{\eta}_{bg}(t)""",
            caption = "Standard continuous-time MEMS gyroscope stochastic model used in VIO and ES-EKF pipelines (e.g. Forster et al., Kalibr)."
        ),
        TextbookBlock.Callout(
            kind = CalloutKind.HARDWARE,
            title = "Why Android Exposes Both Calibrated and Uncalibrated Sensors",
            body = """When an app asks for `TYPE_GYROSCOPE` or `TYPE_MAGNETIC_FIELD`, Android's sensor hub silently subtracts its own background bias estimate. In this chapter's labs, we deliberately tap `TYPE_GYROSCOPE_UNCALIBRATED` and `TYPE_MAGNETIC_FIELD_UNCALIBRATED` so you can see the **true raw hardware distortion**—and compare your own calibration directly against Android's factory estimate!"""
        ),

        // 3.2
        TextbookBlock.Heading("3.2", "Gyroscope Bias vs. Angle Random Walk: O(t) vs. O(√t) Drift"),
        TextbookBlock.Prose(
            """Leave your phone completely motionless on a desk (\(\boldsymbol{\omega}_B = \mathbf{0}\)) and integrate the raw gyroscope on \(SO(3)\). Even though the phone never moves, its estimated attitude drifts away! Two distinct physical mechanisms drive that drift—and they scale completely differently with time \(t\):"""
        ),
        TextbookBlock.Equation(
            latex = """\delta\theta(t) = \underbrace{b_g \, t}_{\text{deterministic bias } O(t)} + \underbrace{\int_0^t \eta_g(s)\,ds}_{\text{Angle Random Walk } O(\sqrt{t})}, \qquad \mathrm{Std}\!\left(\int_0^t \eta_g(s)\,ds\right) = N\sqrt{t}""",
            caption = """A constant bias causes linear drift \(O(t)\); zero-mean white rate noise integrates into Brownian motion whose standard deviation grows as \(N\sqrt{t}\)."""
        ),
        TextbookBlock.Derivation(
            title = """Deriving Discrete Gyro Noise \(\sigma_d = N\sqrt{f_s}\) and Angle Random Walk Variance""",
            steps = listOf(
                DerivationStep(
                    prose = """Model continuous-time white rate noise \(\eta_g(t)\) with power spectral density \(N^2\) via the Dirac autocorrelation \(\mathbb{E}[\eta_g(t)\eta_g(s)] = N^2 \delta(t - s)\). Integrate \(\eta_g\) over \([0, t]\):""",
                    equationLatex = """\mathrm{Var}\!\left(\int_0^t \eta_g(s)\,ds\right) = \int_0^t \int_0^t N^2 \delta(s - u)\,ds\,du = N^2 t"""
                ),
                DerivationStep(
                    prose = """Taking the square root gives \(\sigma_{\theta}(t) = N\sqrt{t}\)—hence the name **Angle Random Walk (ARW)** with units \(\text{rad}/\sqrt{\text{s}}\) (or \({}^\circ/\sqrt{\text{hr}}\) on IMU datasheets). Now connect \(N\) to the discrete per-sample noise \(\sigma_d\) at sampling interval \(\Delta t = 1/f_s\): over one step \(\Delta\theta_k = \tilde{\omega}_k \Delta t\), the variance must equal \(N^2 \Delta t\):""",
                    equationLatex = """\mathrm{Var}(\tilde{\omega}_k \Delta t) = \sigma_d^2 \Delta t^2 = N^2 \Delta t \implies \sigma_d = \frac{N}{\sqrt{\Delta t}} = N\sqrt{f_s}"""
                ),
                DerivationStep(
                    prose = """Notice the crucial consequence for discrete Kalman filters (Chapter 5): sampling faster (higher \(f_s\)) makes **each individual gyro sample noisier** (\(\sigma_d \propto \sqrt{f_s}\)), because wider bandwidth admits more high-frequency white noise—yet the integrated angle error over 1 second stays fixed at \(N\sqrt{1\text{ s}}\)!"""
                )
            )
        ),
        TextbookBlock.LabCheckpoint(
            title = "Watch Raw Gyro Bias Drift vs. Static Calibration",
            prompt = """Set your phone flat on a desk and open the **Gyro Bias** lab. First watch the amber **Raw Uncalibrated** rig creep steadily away from the identity frame while the phone sits completely still. Then tap **Calibrate Bias (3s)** and **Zero Both**—watch the compensated cyan rig lock solid while the raw rig keeps drifting!""",
            buttonLabel = "Launch Gyro Bias Lab",
            targetLabKey = "gyro_bias"
        ),

        // 3.3
        TextbookBlock.Heading("3.3", "Allan Variance: Separating Noise Regimes Across Time Scales τ"),
        TextbookBlock.Prose(
            """Suppose you record a stationary gyroscope for 30 seconds or 30 minutes. Why not just compute the ordinary sample variance? Because **ordinary variance diverges** for non-stationary processes like bias random walk—it depends on how long you recorded and lumps white noise, flicker noise, and bias drift into a single meaningless number!

David Allan (1966) solved this by comparing **adjacent cluster averages** of duration \(\tau = m\tau_0\). Using cumulative integrated angles \(\theta_k = \tau_0 \sum_{j=0}^{k-1} \tilde{\omega}_j\), the **overlapping Allan variance** (IEEE Std 952) is:"""
        ),
        TextbookBlock.Equation(
            latex = """\sigma_A^2(\tau) = \frac{1}{2\tau^2 (N_{\text{s}} - 2m + 1)} \sum_{k=0}^{N_{\text{s}} - 2m} \left(\theta_{k+2m} - 2\theta_{k+m} + \theta_k\right)^2""",
            caption = """Overlapping Allan variance (IEEE Std 952): uses all \(N_{\text{s}} - 2m + 1\) overlapping second differences of the cumulative angle \(\theta\)."""
        ),
        TextbookBlock.Prose(
            """Plotting \(\log_{10} \sigma_A(\tau)\) versus \(\log_{10} \tau\) reveals a classic U-shaped "bucket" whose **slopes uniquely fingerprint every stochastic noise process** inside your MEMS chip:
• **Slope \(-1/2\) (short \(\tau\)):** White rate noise (ARW). Averaging over longer \(\tau\) beats down white noise as \(\sigma_A(\tau) = N / \sqrt{\tau}\). Reading the line at \(\tau = 1\text{ s}\) directly yields \(N\)!
• **Slope \(0\) (bottom of bucket):** Flicker **Bias Instability** \(B\). Beyond an optimal averaging time \(\tau^*\), averaging longer stops helping because \(1/f\) electronics noise floors the curve at \(\sigma_{A,\min} \approx 0.664\,B\) (on short \(15\text{–}30\text{ s}\) captures, \(\sigma_{A,\min}/0.664\) gives an upper bound on \(B\)).
• **Slope \(+1/2\) (long \(\tau\)):** **Rate Random Walk** \(K\) (\(\sigma_A(\tau) = K\sqrt{\tau/3}\))—the bias itself wanders away over minutes/hours."""
        ),
        TextbookBlock.Derivation(
            title = "Why White Noise Produces an Exact −1/2 Log–Log Slope",
            steps = listOf(
                DerivationStep(
                    prose = """Let \(\bar{\omega}_k(\tau) = \frac{\theta_{k+m} - \theta_k}{\tau}\) be the average of \(m\) i.i.d. white noise samples with discrete variance \(\sigma_d^2 = N^2 / \tau_0\). Its variance is reduced by \(m\):""",
                    equationLatex = """\mathrm{Var}\!\left(\bar{\omega}_k(\tau)\right) = \frac{\sigma_d^2}{m} = \frac{N^2}{m\tau_0} = \frac{N^2}{\tau}"""
                ),
                DerivationStep(
                    prose = """Adjacent clusters \(\bar{\omega}_k(\tau)\) and \(\bar{\omega}_{k+m}(\tau)\) do not overlap, so they are statistically independent. Therefore the expected squared difference is:""",
                    equationLatex = """\sigma_A^2(\tau) = \frac{1}{2}\,\mathbb{E}\!\left[\left(\bar{\omega}_{k+m}(\tau) - \bar{\omega}_k(\tau)\right)^2\right] = \frac{1}{2}\left(\frac{N^2}{\tau} + \frac{N^2}{\tau}\right) = \frac{N^2}{\tau}"""
                ),
                DerivationStep(
                    prose = """Taking base-10 logarithms of the Allan deviation \(\sigma_A(\tau) = N\,\tau^{-1/2}\) gives a straight line with slope exactly \(-1/2\) and intercept \(\log_{10} N\) at \(\tau = 1\text{ s}\):""",
                    equationLatex = """\log_{10}\sigma_A(\tau) = -\frac{1}{2}\log_{10}\tau + \log_{10} N"""
                )
            )
        ),
        TextbookBlock.Callout(
            kind = CalloutKind.INTUITION,
            title = "What Happens to a Constant Bias in the Allan Plot?",
            body = """Notice the second difference \((\theta_{k+2m} - \theta_{k+m}) - (\theta_{k+m} - \theta_k) = \tau(\bar{\omega}_{k+m} - \bar{\omega}_k)\): any **constant** static bias \(b_g\) cancels out identically! Allan variance isolates *time-varying* noise and drift completely cleanly from constant offsets."""
        ),
        TextbookBlock.LabCheckpoint(
            title = "Measure Your Phone's Real Allan Deviation Curve",
            prompt = """Place your phone flat on a sturdy table (don't touch the table!) and open the **Allan Dev** lab. Tap **Start Static Capture** and let it record for 15–30 seconds (at 400 Hz that's 6,000–12,000 samples!). Watch your phone's real X/Y/Z curves hug the dashed theoretical **−1/2 slope** white-noise guide line and read off your IMU's real ARW \(N\) and Bias Instability \(B\).""",
            buttonLabel = "Launch Allan Deviation Lab",
            targetLabKey = "allan_dev"
        ),

        // 3.4
        TextbookBlock.Heading("3.4", "3D Magnetometer Calibration: From Skewed Ellipsoid to Centered Sphere"),
        TextbookBlock.Prose(
            """If you rotate an **ideal** 3-axis magnetometer through every possible 3D orientation in a uniform Earth magnetic field \(\mathbf{B}_W\) of magnitude \(B_0 = \|\mathbf{B}_W\|\), the tip of the measured vector \(\mathbf{m}_i = R_{WB,i}^\top \mathbf{B}_W\) traces a perfect **sphere of radius \(B_0\) centered at the origin**: \(\|\mathbf{m}_i\|^2 = B_0^2\).

Inside a real smartphone—packed next to speakers, wireless charging coils, and steel shielding—the raw measurement obeys:"""
        ),
        TextbookBlock.Equation(
            latex = """\mathbf{y}_i = \mathbf{S}_{\text{soft}}\,\mathbf{m}_i + \mathbf{b}_{\text{hard}} + \boldsymbol{\eta}_i, \qquad \|\mathbf{m}_i\| = B_0""",
            caption = """Hard-iron bias \(\mathbf{b}_{\text{hard}}\) shifts the sphere off the origin; soft-iron matrix \(\mathbf{S}_{\text{soft}}\) stretches and shears it into a tilted 3D ellipsoid."""
        ),
        TextbookBlock.Prose(
            """Because \(\mathbf{m}_i = \mathbf{S}_{\text{soft}}^{-1}(\mathbf{y}_i - \mathbf{b}_{\text{hard}})\) has constant norm \(B_0\), every raw measurement \(\mathbf{y}_i\) satisfies the algebraic equation of a **general 3D ellipsoid** (using \(Q_{\text{phys}}\) for the ellipsoid quadric to keep it distinct from the Kalman process-noise matrix \(Q\) in Chapter 5):"""
        ),
        TextbookBlock.Equation(
            latex = """(\mathbf{y}_i - \mathbf{b}_{\text{hard}})^\top Q_{\text{phys}}\,(\mathbf{y}_i - \mathbf{b}_{\text{hard}}) = 1, \qquad Q_{\text{phys}} = \frac{1}{B_0^2}\left(\mathbf{S}_{\text{soft}}\mathbf{S}_{\text{soft}}^\top\right)^{-1} \succ 0""",
            caption = """Ellipsoid constraint satisfied by distorted magnetometer readings. Fitting \(Q_{\text{phys}}\) and \(\mathbf{b}_{\text{hard}}\) requires no ground-truth orientation!"""
        ),
        TextbookBlock.Derivation(
            title = "Solving Hard- & Soft-Iron Calibration via Linear Least Squares & Matrix Square Root",
            steps = listOf(
                DerivationStep(
                    prose = """First shift all samples by their sample mean \(\tilde{\mathbf{y}}_i = \mathbf{y}_i - \bar{\mathbf{y}}\) (guaranteeing the cloud surrounds the origin even under huge hard-iron offsets). Expand the ellipsoid equation into a **9-parameter linear system** in \(\mathbf{v} = [\tilde{q}_{xx}, \tilde{q}_{yy}, \tilde{q}_{zz}, \tilde{q}_{xy}, \tilde{q}_{xz}, \tilde{q}_{yz}, u_x, u_y, u_z]^\top\):""",
                    equationLatex = """\tilde{q}_{xx}x^2 + \tilde{q}_{yy}y^2 + \tilde{q}_{zz}z^2 + 2\tilde{q}_{xy}xy + 2\tilde{q}_{xz}xz + 2\tilde{q}_{yz}yz + 2u_x x + 2u_y y + 2u_z z = 1"""
                ),
                DerivationStep(
                    prose = """Stacking all \(N\) samples gives \(D\mathbf{v} \approx \mathbf{1}\), solved in closed form via the \(9\times 9\) normal equations \((D^\top D)\mathbf{v} = D^\top \mathbf{1}\). Reassemble the unscaled symmetric quadric \(\tilde{Q}\) and linear vector \(\mathbf{u}\), and complete the square to recover the center \(\tilde{\mathbf{c}}\) and scale \(\kappa\):""",
                    equationLatex = """\tilde{\mathbf{c}} = -\tilde{Q}^{-1}\mathbf{u}, \qquad \mathbf{b}_{\text{hard}} = \bar{\mathbf{y}} + \tilde{\mathbf{c}}, \qquad \kappa = 1 + \tilde{\mathbf{c}}^\top \tilde{Q} \tilde{\mathbf{c}}"""
                ),
                DerivationStep(
                    prose = """Now \((\mathbf{y} - \mathbf{b}_{\text{hard}})^\top Q_{\text{phys}}(\mathbf{y} - \mathbf{b}_{\text{hard}}) = 1\) where \(Q_{\text{phys}} = \tilde{Q}/\kappa \succ 0\). Eigendecompose \(Q_{\text{phys}} = V \Lambda V^\top\); the ellipsoid's semi-axis lengths are \(a_k = 1/\sqrt{\lambda_k}\), and we pick the volume-preserving reference radius \(B_0 = (a_1 a_2 a_3)^{1/3}\)."""
                ),
                DerivationStep(
                    prose = """Finally, to map the ellipsoid back onto a sphere of radius \(B_0\) **without introducing an arbitrary rotation of the sensor axes**, choose the unique **symmetric positive-definite square root** \(A_{\text{soft}} = B_0 Q_{\text{phys}}^{1/2} = B_0 V \Lambda^{1/2} V^\top\):""",
                    equationLatex = """\mathbf{B}_{\text{cal}} = A_{\text{soft}}(\mathbf{y} - \mathbf{b}_{\text{hard}}) \implies \|\mathbf{B}_{\text{cal}}\|^2 = B_0^2\,(\mathbf{y} - \mathbf{b}_{\text{hard}})^\top Q_{\text{phys}}(\mathbf{y} - \mathbf{b}_{\text{hard}}) = B_0^2"""
                )
            )
        ),
        TextbookBlock.Callout(
            kind = CalloutKind.KEY_TAKEAWAY,
            title = "Why You Have to Wave Your Phone in a 3D Figure-8",
            body = """Fitting a 9-parameter ellipsoid requires points spanning **all 3 spatial dimensions** (all 8 octants around the center). If you only spin your phone flat on a table (2D circle), \(\tilde{Q}\) is rank-deficient along \(Z\)—which is why every smartphone compass prompts you to wave in a 3D figure-8! When coverage is incomplete, our solver safely falls back to a 4-parameter hard-iron sphere fit until you cover 3D space."""
        ),
        TextbookBlock.LabCheckpoint(
            title = "Capture & Snap Your Phone's Real 3D Magnetic Ellipsoid",
            prompt = """Open the **Mag Ellipsoid** lab, tap **Start Figure-8**, and slowly wave your phone in a full 3D figure-8 until all **8/8 octants** fill up (watch the raw purple dots trace an off-center cloud in 3D!). Tap **Fit Ellipsoid**, then toggle **Raw vs. Calibrated** to watch the entire 3D point cloud snap cleanly onto the centered cyan unit sphere and see \(\sigma(\|\mathbf{B}\|)\) collapse!""",
            buttonLabel = "Launch Mag Ellipsoid Lab",
            targetLabKey = "mag_ellipsoid"
        )
    ),
    selfChecks = listOf(
        SelfCheckQuestion(
            question = """If you double your gyroscope sampling rate from \(200\text{ Hz}\) to \(400\text{ Hz}\), does the per-sample discrete standard deviation \(\sigma_d\) get smaller, stay the same, or get larger?""",
            answer = """It gets **larger** by \(\sqrt{2}\)! Because \(\sigma_d = N\sqrt{f_s}\), doubling the sampling rate doubles the bandwidth of white thermal noise entering each sample. However, because \(\Delta t\) is simultaneously halved, the integrated orientation uncertainty over 1 second (\(\sigma_\theta(1\text{ s}) = N\sqrt{1}\)) remains **unchanged**—while higher \(f_s\) dramatically reduces BCH coning error from Chapter 2!"""
        ),
        SelfCheckQuestion(
            question = """Why can we recover the symmetric soft-iron matrix \(A_{\text{soft}} = B_0 Q_{\text{phys}}^{1/2}\) from magnetometer data alone, but NOT an arbitrary orthogonal rotation \(R_{\text{mis}}\) between the magnetometer die and the phone body?""",
            answer = """Any orthogonal matrix \(R_{\text{mis}}\) preserves norms: \(\|R_{\text{mis}}\mathbf{B}_{\text{cal}}\| = \|\mathbf{B}_{\text{cal}}\| = B_0\). Since ellipsoid fitting only uses the scalar sphere constraint \(\|\mathbf{m}_i\| = B_0\), it determines \(\mathbf{S}_{\text{soft}}\mathbf{S}_{\text{soft}}^\top\) uniquely (symmetric part), leaving an unobservable 3D rotation freedom. Taking the symmetric positive-definite square root ensures we don't invent any spurious rotation; finding die misalignment requires comparing against another sensor (like the gyroscope or camera)."""
        ),
        SelfCheckQuestion(
            question = """In an Allan deviation plot, why do you see a rising \(+1/2\) slope only after long captures (minutes to hours), while a 20-second desk capture is dominated by the \(-1/2\) slope?""",
            answer = """Over short cluster times (\(\tau \sim 0.01\text{–}3\text{ s}\)), high-frequency white rate noise (\(\propto \tau^{-1/2}\)) completely dominates over slow thermal bias wander (\(\propto \tau^{+1/2}\)). Only after averaging long enough that white noise drops below the bias instability floor (\(\tau \sim 10\text{–}100\text{ s}\) on modern smartphone IMUs) do bias instability (\(0\) slope) and rate random walk (\(+1/2\) slope) emerge."""
        )
    )
)
