package com.robotics.textbook.ui.chapters

import android.hardware.SensorManager
import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.clickable
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.verticalScroll
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.automirrored.filled.ArrowBack
import androidx.compose.material.icons.automirrored.filled.MenuBook
import androidx.compose.material.icons.filled.Pause
import androidx.compose.material.icons.filled.PlayArrow
import androidx.compose.material.icons.filled.Refresh
import androidx.compose.material.icons.filled.RestartAlt
import androidx.compose.material3.Button
import androidx.compose.material3.ButtonDefaults
import androidx.compose.material3.ExperimentalMaterial3Api
import androidx.compose.material3.Icon
import androidx.compose.material3.IconButton
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.Scaffold
import androidx.compose.material3.Slider
import androidx.compose.material3.SliderDefaults
import androidx.compose.material3.Text
import androidx.compose.material3.TopAppBar
import androidx.compose.material3.TopAppBarDefaults
import androidx.compose.runtime.Composable
import androidx.compose.runtime.DisposableEffect
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableFloatStateOf
import androidx.compose.runtime.mutableIntStateOf
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import com.robotics.textbook.gl.GlSceneRenderer
import com.robotics.textbook.gl.SceneBody
import com.robotics.textbook.gl.SceneState
import com.robotics.textbook.gl.SceneTrail
import com.robotics.textbook.gl.SceneVector
import com.robotics.textbook.gl.Viewport3D
import com.robotics.textbook.math.Chapter2ManifoldEngine
import com.robotics.textbook.math.ManifoldLabState
import com.robotics.textbook.math.SO3
import com.robotics.textbook.math.Vec3
import com.robotics.textbook.sensors.ImuSensorHub
import com.robotics.textbook.sensors.Vec3RingBuffer
import com.robotics.textbook.ui.components.LatexFormulaCard
import com.robotics.textbook.ui.components.TheorySection
import com.robotics.textbook.ui.components.TheorySheet
import com.robotics.textbook.ui.theme.LabColors
import kotlinx.coroutines.flow.MutableStateFlow
import kotlin.math.PI
import kotlin.math.roundToInt

private enum class Chapter2Mode(val label: String) {
    EULER_VS_SO3("Euler vs SO(3)"),
    LIE_ALGEBRA_BALL("so(3) π-Ball"),
    CONING_DT("Δt Coning")
}

private enum class CompareLayout(val label: String) {
    SIDE_BY_SIDE("Side-by-Side"),
    OVERLAY("Overlay")
}

private val CHAPTER_2_THEORY = listOf(
    TheorySection(
        heading = "1. The Lie Group SO(3) & Exponential Map",
        equation = """R_{k+1} = R_k \exp\!\left([\boldsymbol{\omega}_k]_\times \Delta t\right), \quad \exp([\boldsymbol{\phi}]_\times) = I + \frac{\sin\theta}{\theta}[\boldsymbol{\phi}]_\times + \frac{1-\cos\theta}{\theta^2}[\boldsymbol{\phi}]_\times^2""",
        body = """3D rotations form the non-Abelian Lie group \(SO(3) = \{R \in \mathbb{R}^{3\times 3} \mid R^\top R = I,\; \det R = +1\}\). Rather than adding angles in Euclidean space, we integrate body-frame angular velocity \(\boldsymbol{\omega}_B\) directly on the curved manifold via Rodrigues' formula, preserving \(R^\top R = I\) to machine precision with zero singularities."""
    ),
    TheorySection(
        heading = "2. Why Euler Angles Fail: Gimbal Lock",
        equation = """\begin{bmatrix} \dot{\phi} \\ \dot{\theta} \\ \dot{\psi} \end{bmatrix} = \begin{bmatrix} 1 & \sin\phi\tan\theta & \cos\phi\tan\theta \\ 0 & \cos\phi & -\sin\phi \\ 0 & \sin\phi\sec\theta & \cos\phi\sec\theta \end{bmatrix} \boldsymbol{\omega}_B""",
        body = """For intrinsic Z–Y–X Euler angles \((\psi, \theta, \phi)\), the kinematic Jacobian contains \(\tan\theta\) and \(\sec\theta = 1/\cos\theta\). As pitch approaches \(\theta \to \pm 90^\circ\), the roll and yaw axes align and \(\sec\theta \to \infty\): tiny gyro readings trigger massive roll/yaw jumps, causing the Euler frame to diverge permanently from the true \(SO(3)\) frame."""
    ),
    TheorySection(
        heading = "3. The Lie Algebra so(3) & π-Ball Topology",
        equation = """\boldsymbol{\phi} = \log(R) = \theta\mathbf{u} \in \mathbb{R}^3, \quad \theta \in [0, \pi], \qquad \dot{\boldsymbol{\phi}} = J_r^{-1}(\boldsymbol{\phi})\,\boldsymbol{\omega}_B""",
        body = """Every rotation \(R \in SO(3)\) maps to a rotation vector \(\boldsymbol{\phi} = \theta\mathbf{u}\) inside the solid ball of radius \(\pi\). Opposite points on the boundary sphere represent the exact same rotation (\(+\pi\mathbf{u} \sim -\pi\mathbf{u}\)), giving \(SO(3)\) the topology of \(\mathbb{R}P^3\). Notice also that \(\dot{\boldsymbol{\phi}} = J_r^{-1}(\boldsymbol{\phi})\boldsymbol{\omega}_B \neq \boldsymbol{\omega}_B\) once \(\theta\) is large — the inverse right Jacobian \(J_r^{-1}(\boldsymbol{\phi})\) corrects for the curvature of the manifold."""
    ),
    TheorySection(
        heading = "4. Non-Commutativity & Coning Error (BCH Formula)",
        equation = """\exp(A)\exp(B) = \exp\!\left(A + B + \tfrac{1}{2}[A, B] + \tfrac{1}{12}[A,[A,B]] + \cdots\right)""",
        body = """By the Baker–Campbell–Hausdorff (BCH) formula, replacing fine steps \(\prod_i \exp([\boldsymbol{\omega}_i]_\times \delta t_i)\) with one coarse step \(\exp\!\left(\sum_i [\boldsymbol{\omega}_i]_\times \delta t_i\right)\) is exact if and only if all \(\boldsymbol{\omega}_i\) commute (single-axis rotation, where \([A,B] = AB - BA = 0\)). During multi-axis coning motion, the ignored Lie bracket \(\frac{1}{2}[\boldsymbol{\omega}_1, \boldsymbol{\omega}_2]\Delta t^2\) produces systematic drift measured cleanly by the geodesic error \(e_{\text{geo}} = \|R_{\text{coarse}} \boxminus R_{\text{fine}}\|\)."""
    ),
    TheorySection(
        heading = "Try These Experiments Now",
        body = """• Experiment A (Gimbal Lock): On the Euler vs SO(3) tab, tap Zero Pose, then pitch the phone smoothly toward \(\pm 90^\circ\) (vertical) and twist slightly — watch \(|\sec\theta|\) turn red and the amber Euler rig snap away from the cyan \(SO(3)\) rig.
• Experiment B (Antipodal Jump): Switch to the so(3) π-Ball tab, tap Zero Pose, and rotate the phone steadily past \(180^\circ\) around any axis — watch the cyan vector hit the sphere boundary and teleport to the opposite pole while the jump counter increments.
• Experiment C (Commuting vs Coning): Switch to Δt Coning, set decimation to 40×–60×, and tap Zero Pose. First spin around a single axis (+Z) — notice \(e_{\text{geo}} \approx 0^\circ\)! Now stir the phone in a brisk conical circle — watch \(e_{\text{geo}}\) climb steadily from pure Lie-bracket non-commutativity."""
    )
)

@OptIn(ExperimentalMaterial3Api::class)
@Composable
fun Chapter2Screen(onBack: () -> Unit) {
    val context = LocalContext.current
    val renderer = remember { GlSceneRenderer() }
    val engine = remember { Chapter2ManifoldEngine() }
    val phiTrailBuffer = remember { Vec3RingBuffer(240) }

    val labStateFlow = remember { MutableStateFlow(ManifoldLabState()) }
    val labState by labStateFlow.collectAsState()

    var mode by remember { mutableStateOf(Chapter2Mode.EULER_VS_SO3) }
    var layout by remember { mutableStateOf(CompareLayout.SIDE_BY_SIDE) }
    var paused by remember { mutableStateOf(false) }
    var showTheory by remember { mutableStateOf(false) }
    var decimationSlider by remember { mutableFloatStateOf(20f) }

    // 1-second static bias calibration state
    var calibratingBias by remember { mutableStateOf(false) }
    var biasCount by remember { mutableIntStateOf(0) }

    // Mutable high-rate callback state guarded by engine lock
    val highRateHolder = remember {
        object {
            var lastTsNs: Long = 0L
            var lastUiEmitNs: Long = 0L
            var lastTrailEmitNs: Long = 0L
            var collectingBias: Boolean = false
            var biasSum: Vec3 = Vec3.ZERO
            var biasSamples: Int = 0
            var biasStartNs: Long = 0L
        }
    }

    val sensorHub = remember {
        ImuSensorHub(
            context = context,
            samplingDelay = SensorManager.SENSOR_DELAY_FASTEST,
            onGyroSample = { tsNs, rawOmega ->
                synchronized(engine) {
                    if (highRateHolder.collectingBias) {
                        if (highRateHolder.biasStartNs == 0L) highRateHolder.biasStartNs = tsNs
                        highRateHolder.biasSum += rawOmega
                        highRateHolder.biasSamples++
                        if (tsNs - highRateHolder.biasStartNs >= 1_000_000_000L && highRateHolder.biasSamples > 10) {
                            engine.gyroBias = highRateHolder.biasSum / highRateHolder.biasSamples.toDouble()
                            highRateHolder.collectingBias = false
                            calibratingBias = false
                            biasCount = highRateHolder.biasSamples
                        }
                    }

                    val prev = highRateHolder.lastTsNs
                    highRateHolder.lastTsNs = tsNs
                    if (prev > 0L && tsNs > prev) {
                        val dtSec = ((tsNs - prev) * 1e-9).coerceIn(0.0, 0.05)
                        val updated = engine.step(rawOmega, dtSec)

                        if (tsNs - highRateHolder.lastTrailEmitNs >= 25_000_000L) {
                            highRateHolder.lastTrailEmitNs = tsNs
                            // Normalize pi-ball radius to 1.0 in OpenGL space
                            phiTrailBuffer.add(updated.phiLog / PI)
                        }

                        if (tsNs - highRateHolder.lastUiEmitNs >= 20_000_000L) {
                            highRateHolder.lastUiEmitNs = tsNs
                            labStateFlow.value = updated
                        }
                    }
                }
            }
        )
    }

    val sensorSnapshot by sensorHub.snapshot.collectAsState()

    fun resetIntegrators() {
        synchronized(engine) {
            engine.reset()
            phiTrailBuffer.clear()
            highRateHolder.lastTsNs = 0L
            labStateFlow.value = ManifoldLabState(gyroBias = engine.gyroBias)
        }
    }

    fun startBiasCalibration() {
        synchronized(engine) {
            highRateHolder.biasSum = Vec3.ZERO
            highRateHolder.biasSamples = 0
            highRateHolder.biasStartNs = 0L
            highRateHolder.collectingBias = true
            calibratingBias = true
            biasCount = 0
        }
    }

    DisposableEffect(sensorHub) {
        sensorHub.start()
        onDispose { sensorHub.stop() }
    }

    // Build OpenGL 3D SceneState according to active lab mode
    val sceneState = when (mode) {
        Chapter2Mode.EULER_VS_SO3 -> {
            val isOverlay = layout == CompareLayout.OVERLAY
            val leftOffset = if (isOverlay) Vec3.ZERO else Vec3(-0.78, 0.0, 0.0)
            val rightOffset = if (isOverlay) Vec3.ZERO else Vec3(0.78, 0.0, 0.0)
            SceneState(
                bodyRotation = labState.rSo3,
                showPrimaryBody = true,
                primaryOffset = leftOffset,
                secondaryBodies = listOf(
                    SceneBody(
                        rotation = labState.rEuler,
                        offset = rightOffset,
                        wireframeR = if (labState.nearGimbalLock) 0.96f else 0.98f,
                        wireframeG = if (labState.nearGimbalLock) 0.25f else 0.75f,
                        wireframeB = if (labState.nearGimbalLock) 0.37f else 0.14f,
                        wireframeOnly = isOverlay,
                        drawAxes = true
                    )
                ),
                showGrid = true,
                showUnitSphere = false,
                showWorldAxes = isOverlay
            )
        }

        Chapter2Mode.LIE_ALGEBRA_BALL -> {
            val phiScaled = labState.phiLog / PI
            // Scale tangent velocity phi_dot for clear visibility originating at tip of phi
            val phiDotScaled = (labState.phiDot / 8.0)
            SceneState(
                bodyRotation = SO3.IDENTITY,
                showPrimaryBody = false,
                showGrid = true,
                showUnitSphere = true,
                showWorldAxes = true,
                vectors = listOf(
                    // Rotation vector phi = theta * u inside the pi-ball
                    SceneVector(value = phiScaled, r = 0.13f, g = 0.83f, b = 0.93f, inBodyFrame = false),
                    // Instantaneous tangent velocity phi_dot = Jr^-1(phi) * omega at the tip of phi
                    SceneVector(value = phiDotScaled, r = 0.98f, g = 0.75f, b = 0.14f, inBodyFrame = false, origin = phiScaled)
                ),
                trails = listOf(
                    SceneTrail(
                        points = phiTrailBuffer.snapshot(),
                        r = 0.22f,
                        g = 0.74f,
                        b = 0.97f,
                        breakJumpThreshold = 1.25
                    )
                )
            )
        }

        Chapter2Mode.CONING_DT -> {
            val isOverlay = layout == CompareLayout.OVERLAY
            val leftOffset = if (isOverlay) Vec3.ZERO else Vec3(-0.78, 0.0, 0.0)
            val rightOffset = if (isOverlay) Vec3.ZERO else Vec3(0.78, 0.0, 0.0)
            SceneState(
                bodyRotation = labState.rSo3,
                showPrimaryBody = true,
                primaryOffset = leftOffset,
                secondaryBodies = listOf(
                    SceneBody(
                        rotation = labState.rCoarse,
                        offset = rightOffset,
                        wireframeR = 0.75f,
                        wireframeG = 0.52f,
                        wireframeB = 0.99f,
                        wireframeOnly = isOverlay,
                        drawAxes = true
                    )
                ),
                showGrid = true,
                showUnitSphere = false,
                showWorldAxes = isOverlay
            )
        }
    }

    val (activeFormula, activeColorHex) = when (mode) {
        Chapter2Mode.EULER_VS_SO3 ->
            """R_{k+1} = R_k \exp([\boldsymbol{\omega}_k]_\times \Delta t) \quad\text{vs.}\quad \dot{\boldsymbol{\eta}} = E(\boldsymbol{\eta})\,\boldsymbol{\omega}_B""" to "#38BDF8"
        Chapter2Mode.LIE_ALGEBRA_BALL ->
            """\boldsymbol{\phi} = \log(R) = \theta\mathbf{u}, \qquad \dot{\boldsymbol{\phi}} = J_r^{-1}(\boldsymbol{\phi})\,\boldsymbol{\omega}_B""" to "#22D3EE"
        Chapter2Mode.CONING_DT ->
            """e_{\text{geo}} = \left\| R_{\text{coarse}} \boxminus R_{\text{fine}} \right\| = \left\| \log(R_{\text{fine}}^\top R_{\text{coarse}}) \right\|""" to "#C084FC"
    }

    Scaffold(
        containerColor = LabColors.Background,
        topBar = {
            TopAppBar(
                title = {
                    Column {
                        Text("Ch 2: Rotations & SO(3)", fontSize = 16.sp, fontWeight = FontWeight.SemiBold)
                        Text(
                            text = if (paused) "PAUSED — Drag to inspect 3D"
                            else "LIVE • Gyro ${"%.0f".format(sensorSnapshot.gyroHz)} Hz",
                            color = if (paused) LabColors.Accel else LabColors.TextSecondary,
                            fontSize = 11.sp,
                            fontFamily = FontFamily.Monospace
                        )
                    }
                },
                navigationIcon = {
                    IconButton(onClick = onBack) {
                        Icon(Icons.AutoMirrored.Filled.ArrowBack, contentDescription = "Back")
                    }
                },
                actions = {
                    IconButton(onClick = {
                        paused = !paused
                        sensorHub.paused = paused
                        if (!paused) {
                            synchronized(engine) { highRateHolder.lastTsNs = 0L }
                        }
                    }) {
                        Icon(
                            if (paused) Icons.Default.PlayArrow else Icons.Default.Pause,
                            contentDescription = if (paused) "Resume" else "Pause",
                            tint = if (paused) LabColors.Accel else LabColors.TextPrimary
                        )
                    }
                    IconButton(onClick = { resetIntegrators() }) {
                        Icon(Icons.Default.RestartAlt, contentDescription = "Zero Pose", tint = LabColors.TextPrimary)
                    }
                    IconButton(onClick = { renderer.camera.reset() }) {
                        Icon(Icons.Default.Refresh, contentDescription = "Reset Camera")
                    }
                    IconButton(onClick = { showTheory = true }) {
                        Icon(Icons.AutoMirrored.Filled.MenuBook, contentDescription = "Theory Notes", tint = LabColors.Accent)
                    }
                },
                colors = TopAppBarDefaults.topAppBarColors(
                    containerColor = LabColors.Surface,
                    titleContentColor = LabColors.TextPrimary,
                    navigationIconContentColor = LabColors.TextPrimary,
                    actionIconContentColor = LabColors.TextPrimary
                )
            )
        }
    ) { padding ->
        Column(
            modifier = Modifier
                .fillMaxSize()
                .padding(padding)
                .verticalScroll(rememberScrollState())
                .padding(horizontal = 14.dp, vertical = 10.dp),
            verticalArrangement = Arrangement.spacedBy(10.dp)
        ) {
            // Lab Mode Selector
            Row(
                modifier = Modifier
                    .fillMaxWidth()
                    .clip(RoundedCornerShape(10.dp))
                    .background(LabColors.Surface)
                    .border(1.dp, LabColors.Border, RoundedCornerShape(10.dp))
                    .padding(4.dp),
                horizontalArrangement = Arrangement.spacedBy(4.dp)
            ) {
                Chapter2Mode.entries.forEach { m ->
                    val selected = mode == m
                    Box(
                        modifier = Modifier
                            .weight(1f)
                            .clip(RoundedCornerShape(7.dp))
                            .background(if (selected) LabColors.Accent else Color.Transparent)
                            .clickable { mode = m }
                            .padding(vertical = 8.dp),
                        contentAlignment = Alignment.Center
                    ) {
                        Text(
                            text = m.label,
                            color = if (selected) LabColors.Background else LabColors.TextSecondary,
                            fontSize = 11.5.sp,
                            fontWeight = FontWeight.SemiBold
                        )
                    }
                }
            }

            // 3D OpenGL ES 3.0 Viewport
            Box(
                modifier = Modifier
                    .fillMaxWidth()
                    .height(290.dp)
                    .clip(RoundedCornerShape(16.dp))
                    .border(1.dp, LabColors.Border, RoundedCornerShape(16.dp))
            ) {
                Viewport3D(
                    sceneState = sceneState,
                    renderer = renderer,
                    modifier = Modifier.fillMaxSize()
                )

                // Top-left Overlay / Side-by-Side toggle for comparison modes
                if (mode != Chapter2Mode.LIE_ALGEBRA_BALL) {
                    Row(
                        modifier = Modifier
                            .align(Alignment.TopStart)
                            .padding(10.dp)
                            .clip(RoundedCornerShape(10.dp))
                            .background(LabColors.Surface.copy(alpha = 0.85f))
                            .border(1.dp, LabColors.Border, RoundedCornerShape(10.dp))
                            .padding(3.dp),
                        horizontalArrangement = Arrangement.spacedBy(3.dp)
                    ) {
                        CompareLayout.entries.forEach { lay ->
                            val selected = layout == lay
                            Text(
                                text = lay.label,
                                color = if (selected) LabColors.Background else LabColors.TextSecondary,
                                fontSize = 11.sp,
                                fontWeight = FontWeight.SemiBold,
                                modifier = Modifier
                                    .clip(RoundedCornerShape(7.dp))
                                    .background(if (selected) LabColors.Accent else Color.Transparent)
                                    .clickable { layout = lay }
                                    .padding(horizontal = 9.dp, vertical = 4.dp)
                            )
                        }
                    }
                } else {
                    Text(
                        text = "Sphere radius = π rad (180°)",
                        color = LabColors.TextSecondary,
                        fontSize = 11.sp,
                        fontFamily = FontFamily.Monospace,
                        modifier = Modifier
                            .align(Alignment.TopStart)
                            .padding(10.dp)
                            .background(LabColors.Surface.copy(alpha = 0.85f), RoundedCornerShape(8.dp))
                            .padding(horizontal = 8.dp, vertical = 4.dp)
                    )
                }

                // Gimbal lock warning pill
                if (mode == Chapter2Mode.EULER_VS_SO3 && labState.nearGimbalLock) {
                    Text(
                        text = "GIMBAL LOCK! sec(θ) = ${"%.1f".format(labState.secPitch)}×",
                        color = LabColors.TextPrimary,
                        fontSize = 11.sp,
                        fontWeight = FontWeight.Bold,
                        fontFamily = FontFamily.Monospace,
                        modifier = Modifier
                            .align(Alignment.TopEnd)
                            .padding(10.dp)
                            .background(LabColors.Danger.copy(alpha = 0.9f), RoundedCornerShape(8.dp))
                            .padding(horizontal = 8.dp, vertical = 4.dp)
                    )
                }

                // Bottom-left color legend
                Row(
                    modifier = Modifier
                        .align(Alignment.BottomStart)
                        .padding(10.dp)
                        .background(LabColors.Background.copy(alpha = 0.78f), RoundedCornerShape(8.dp))
                        .padding(horizontal = 8.dp, vertical = 4.dp),
                    horizontalArrangement = Arrangement.spacedBy(10.dp)
                ) {
                    when (mode) {
                        Chapter2Mode.EULER_VS_SO3 -> {
                            Text("■ SO(3) Exp", color = LabColors.Accent, fontSize = 10.5.sp, fontWeight = FontWeight.Bold)
                            Text("■ Euler ZYX", color = if (labState.nearGimbalLock) LabColors.Danger else LabColors.Accel, fontSize = 10.5.sp, fontWeight = FontWeight.Bold)
                        }
                        Chapter2Mode.LIE_ALGEBRA_BALL -> {
                            Text("→ φ = log(R)", color = LabColors.Gyro, fontSize = 10.5.sp, fontWeight = FontWeight.Bold)
                            Text("→ φ̇ = Jr⁻¹ω", color = LabColors.Accel, fontSize = 10.5.sp, fontWeight = FontWeight.Bold)
                        }
                        Chapter2Mode.CONING_DT -> {
                            Text("■ Full-Rate SO(3)", color = LabColors.Accent, fontSize = 10.5.sp, fontWeight = FontWeight.Bold)
                            Text("■ Coarse Δt SO(3)", color = LabColors.Mag, fontSize = 10.5.sp, fontWeight = FontWeight.Bold)
                        }
                    }
                }
            }

            // Live Offline LaTeX Equation Strip
            LatexFormulaCard(latex = activeFormula, accentHex = activeColorHex)

            // Mode-specific Telemetry & Interactive Controls Card
            Column(
                modifier = Modifier
                    .fillMaxWidth()
                    .background(LabColors.Surface, RoundedCornerShape(14.dp))
                    .border(1.dp, LabColors.Border, RoundedCornerShape(14.dp))
                    .padding(14.dp),
                verticalArrangement = Arrangement.spacedBy(12.dp)
            ) {
                when (mode) {
                    Chapter2Mode.EULER_VS_SO3 -> EulerComparisonPanel(labState)
                    Chapter2Mode.LIE_ALGEBRA_BALL -> LieAlgebraBallPanel(labState)
                    Chapter2Mode.CONING_DT -> ConingDecimationPanel(
                        state = labState,
                        gyroHz = sensorSnapshot.gyroHz,
                        decimation = decimationSlider,
                        onDecimationChange = { newVal ->
                            decimationSlider = newVal
                            synchronized(engine) {
                                engine.decimationFactor = newVal.roundToInt().coerceAtLeast(1)
                            }
                        }
                    )
                }

                // Action Row: Zero Pose + 1s Static Gyro Bias Calibration
                Row(
                    modifier = Modifier.fillMaxWidth(),
                    horizontalArrangement = Arrangement.spacedBy(8.dp)
                ) {
                    OutlinedButton(
                        onClick = { resetIntegrators() },
                        modifier = Modifier.weight(1f),
                        shape = RoundedCornerShape(10.dp)
                    ) {
                        Text("Zero Pose (R = I)", fontSize = 12.sp, color = LabColors.Accent)
                    }
                    Button(
                        onClick = { startBiasCalibration() },
                        enabled = !calibratingBias,
                        modifier = Modifier.weight(1f),
                        shape = RoundedCornerShape(10.dp),
                        colors = ButtonDefaults.buttonColors(
                            containerColor = LabColors.SurfaceVariant,
                            contentColor = LabColors.TextPrimary
                        )
                    ) {
                        Text(
                            text = if (calibratingBias) "Hold Still (1s)..." else "Zero Bias (1s)",
                            fontSize = 12.sp
                        )
                    }
                }

                if (biasCount > 0 || labState.gyroBias.norm() > 0.0) {
                    Text(
                        text = "Active gyro bias b_g = (${"%+.4f".format(labState.gyroBias.x)}, ${"%+.4f".format(labState.gyroBias.y)}, ${"%+.4f".format(labState.gyroBias.z)}) rad/s",
                        color = LabColors.TextSecondary,
                        fontSize = 10.5.sp,
                        fontFamily = FontFamily.Monospace
                    )
                }
            }

            Spacer(modifier = Modifier.height(14.dp))
        }
    }

    if (showTheory) {
        TheorySheet(
            title = "Chapter 2 — Rotations & the SO(3) Manifold",
            sections = CHAPTER_2_THEORY,
            onDismiss = { showTheory = false }
        )
    }
}

@Composable
private fun EulerComparisonPanel(state: ManifoldLabState) {
    val deg = 180.0 / PI
    val errDeg = state.eulerGeodesicErrorRad * deg
    val errColor = when {
        errDeg > 10.0 -> LabColors.Danger
        errDeg > 2.0 -> LabColors.Accel
        else -> LabColors.Success
    }
    val secColor = when {
        state.secPitch > 4.0 -> LabColors.Danger
        state.secPitch > 2.0 -> LabColors.Accel
        else -> LabColors.TextPrimary
    }

    Row(
        modifier = Modifier.fillMaxWidth(),
        horizontalArrangement = Arrangement.SpaceBetween
    ) {
        MetricBox("Geodesic Err", "${"%.2f".format(errDeg)}°", errColor)
        MetricBox("|sec θ|", "${"%.2f".format(state.secPitch)}×", secColor)
        MetricBox("‖RᵀR − I‖", "%.1e".format(state.orthogonalityError), LabColors.Accent)
    }

    Column(
        modifier = Modifier
            .fillMaxWidth()
            .background(LabColors.Background, RoundedCornerShape(10.dp))
            .border(1.dp, LabColors.Border, RoundedCornerShape(10.dp))
            .padding(10.dp),
        verticalArrangement = Arrangement.spacedBy(4.dp)
    ) {
        Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.SpaceBetween) {
            Text("Angle (deg)", color = LabColors.TextSecondary, fontSize = 11.sp, modifier = Modifier.weight(1.1f))
            Text("Roll φ", color = LabColors.AxisX, fontSize = 11.sp, fontWeight = FontWeight.Bold, modifier = Modifier.weight(1f))
            Text("Pitch θ", color = LabColors.AxisY, fontSize = 11.sp, fontWeight = FontWeight.Bold, modifier = Modifier.weight(1f))
            Text("Yaw ψ", color = LabColors.AxisZ, fontSize = 11.sp, fontWeight = FontWeight.Bold, modifier = Modifier.weight(1f))
        }
        EulerRow("SO(3) Exp", state.so3EulerAngles.roll * deg, state.so3EulerAngles.pitch * deg, state.so3EulerAngles.yaw * deg, LabColors.Accent)
        EulerRow("Euler ZYX", state.eulerAngles.roll * deg, state.eulerAngles.pitch * deg, state.eulerAngles.yaw * deg, LabColors.Accel)
    }
}

@Composable
private fun EulerRow(label: String, r: Double, p: Double, y: Double, labelColor: Color) {
    Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.SpaceBetween) {
        Text(label, color = labelColor, fontSize = 11.5.sp, fontWeight = FontWeight.SemiBold, modifier = Modifier.weight(1.1f))
        Text("%+.1f°".format(r), color = LabColors.TextPrimary, fontSize = 11.5.sp, fontFamily = FontFamily.Monospace, modifier = Modifier.weight(1f))
        Text("%+.1f°".format(p), color = LabColors.TextPrimary, fontSize = 11.5.sp, fontFamily = FontFamily.Monospace, modifier = Modifier.weight(1f))
        Text("%+.1f°".format(y), color = LabColors.TextPrimary, fontSize = 11.5.sp, fontFamily = FontFamily.Monospace, modifier = Modifier.weight(1f))
    }
}

@Composable
private fun LieAlgebraBallPanel(state: ManifoldLabState) {
    val deg = 180.0 / PI
    val thetaRad = state.phiLog.norm()
    val thetaDeg = thetaRad * deg
    val axis = state.phiLog.normalized()
    val jacDiff = (state.phiDot - state.omegaCorrected).norm()

    Row(
        modifier = Modifier.fillMaxWidth(),
        horizontalArrangement = Arrangement.SpaceBetween
    ) {
        MetricBox("θ = ‖φ‖", "${"%.1f".format(thetaDeg)}°", LabColors.Gyro)
        MetricBox("π-Jumps", "${state.antipodalJumpCount}", LabColors.Accel)
        MetricBox("‖φ̇ − ω‖", "${"%.2f".format(jacDiff)} r/s", LabColors.Mag)
    }

    Column(
        modifier = Modifier
            .fillMaxWidth()
            .background(LabColors.Background, RoundedCornerShape(10.dp))
            .border(1.dp, LabColors.Border, RoundedCornerShape(10.dp))
            .padding(10.dp),
        verticalArrangement = Arrangement.spacedBy(4.dp)
    ) {
        Text(
            text = "φ = log(R) = (${"%+.3f".format(state.phiLog.x)}, ${"%+.3f".format(state.phiLog.y)}, ${"%+.3f".format(state.phiLog.z)}) rad",
            color = LabColors.Gyro,
            fontSize = 11.5.sp,
            fontFamily = FontFamily.Monospace
        )
        Text(
            text = "Axis u     = (${"%+.2f".format(axis.x)}, ${"%+.2f".format(axis.y)}, ${"%+.2f".format(axis.z)})",
            color = LabColors.TextSecondary,
            fontSize = 11.5.sp,
            fontFamily = FontFamily.Monospace
        )
        Text(
            text = "φ̇ = Jr⁻¹ω  = (${"%+.2f".format(state.phiDot.x)}, ${"%+.2f".format(state.phiDot.y)}, ${"%+.2f".format(state.phiDot.z)}) rad/s",
            color = LabColors.Accel,
            fontSize = 11.5.sp,
            fontFamily = FontFamily.Monospace
        )
    }
}

@Composable
private fun ConingDecimationPanel(
    state: ManifoldLabState,
    gyroHz: Double,
    decimation: Float,
    onDecimationChange: (Float) -> Unit
) {
    val decInt = decimation.roundToInt().coerceAtLeast(1)
    val errDeg = state.coningGeodesicErrorRad * 180.0 / PI
    val effectiveHz = if (gyroHz > 1.0) gyroHz / decInt else 0.0
    val errColor = when {
        errDeg > 5.0 -> LabColors.Danger
        errDeg > 1.0 -> LabColors.Accel
        else -> LabColors.Success
    }

    Row(
        modifier = Modifier.fillMaxWidth(),
        horizontalArrangement = Arrangement.SpaceBetween
    ) {
        MetricBox("Coning Err", "${"%.2f".format(errDeg)}°", errColor)
        MetricBox("Step ΔT", "${"%.0f".format(state.coarseWindowMs)} ms", LabColors.Mag)
        MetricBox("Coarse Rate", "${"%.1f".format(effectiveHz)} Hz", LabColors.Accent)
    }

    Column(verticalArrangement = Arrangement.spacedBy(2.dp)) {
        Row(
            modifier = Modifier.fillMaxWidth(),
            horizontalArrangement = Arrangement.SpaceBetween
        ) {
            Text("Δt Decimation Factor", color = LabColors.TextSecondary, fontSize = 12.sp)
            Text(
                text = "${decInt}×",
                color = LabColors.Mag,
                fontSize = 12.sp,
                fontFamily = FontFamily.Monospace,
                fontWeight = FontWeight.Bold
            )
        }
        Slider(
            value = decimation,
            onValueChange = onDecimationChange,
            valueRange = 1f..80f,
            colors = SliderDefaults.colors(
                thumbColor = LabColors.Mag,
                activeTrackColor = LabColors.Mag,
                inactiveTrackColor = LabColors.Border
            )
        )
        Text(
            text = "Spin around 1 axis → 0° error (commutes). Stir in a circular cone → error climbs via Lie bracket [ω₁, ω₂].",
            color = LabColors.TextSecondary,
            fontSize = 11.sp,
            lineHeight = 15.sp
        )
    }
}

@Composable
private fun MetricBox(label: String, value: String, color: Color) {
    Column(horizontalAlignment = Alignment.CenterHorizontally) {
        Text(label, color = LabColors.TextSecondary, fontSize = 10.5.sp)
        Text(
            text = value,
            color = color,
            fontSize = 14.sp,
            fontFamily = FontFamily.Monospace,
            fontWeight = FontWeight.Bold
        )
    }
}
