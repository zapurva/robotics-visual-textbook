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
import androidx.compose.material.icons.filled.PlayArrow
import androidx.compose.material.icons.filled.Refresh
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
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableFloatStateOf
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.saveable.rememberSaveable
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
import androidx.lifecycle.viewmodel.compose.viewModel
import com.robotics.textbook.gl.GlSceneRenderer
import com.robotics.textbook.gl.SceneBody
import com.robotics.textbook.gl.SceneState
import com.robotics.textbook.gl.SceneTrail
import com.robotics.textbook.gl.SceneVector
import com.robotics.textbook.gl.Viewport3D
import com.robotics.textbook.math.ManifoldLabState
import com.robotics.textbook.math.SO3
import com.robotics.textbook.math.Vec3
import com.robotics.textbook.sensors.BindSensorHubToLifecycle
import com.robotics.textbook.sensors.ImuSensorChannel
import com.robotics.textbook.sensors.ImuSensorHub
import com.robotics.textbook.ui.components.LatexFormulaCard
import com.robotics.textbook.ui.components.TextbookReaderView
import com.robotics.textbook.ui.theme.LabColors
import com.robotics.textbook.ui.theme.LabIcons
import kotlin.math.PI
import kotlin.math.roundToInt
import java.util.Locale

private enum class Chapter2Tab(val label: String) {
    READ("Read"),
    EULER_VS_SO3("Euler/SO(3)"),
    LIE_ALGEBRA_BALL("π-Ball"),
    CONING_DT("Δt Coning")
}

private enum class CompareLayout(val label: String) {
    SIDE_BY_SIDE("Side-by-Side"),
    OVERLAY("Overlay")
}

@OptIn(ExperimentalMaterial3Api::class)
@Composable
fun Chapter2Screen(
    onBack: () -> Unit,
    vm: Chapter2LabViewModel = viewModel()
) {
    val context = LocalContext.current
    val renderer = remember { GlSceneRenderer() }
    val engine = vm.engine
    val phiTrailBuffer = vm.phiTrailBuffer

    val labState by vm.labStateFlow.collectAsState()

    var activeTab by rememberSaveable { mutableStateOf(Chapter2Tab.READ) }
    var layout by rememberSaveable { mutableStateOf(CompareLayout.SIDE_BY_SIDE) }
    var paused by remember { mutableStateOf(false) }
    var decimationSlider by rememberSaveable { mutableFloatStateOf(20f) }

    val biasCalUi by vm.biasCalFlow.collectAsState()
    val calibratingBias = biasCalUi.calibrating
    val biasCount = biasCalUi.sampleCount

    LaunchedEffect(decimationSlider) {
        synchronized(engine) {
            engine.decimationFactor = decimationSlider.roundToInt().coerceAtLeast(1)
        }
    }

    val sensorHub = remember {
        ImuSensorHub(
            context = context,
            samplingDelay = SensorManager.SENSOR_DELAY_FASTEST,
            enabledChannels = setOf(ImuSensorChannel.GYRO),
            recordHistory = false,
            onGyroSample = { tsNs, rawOmega ->
                synchronized(engine) {
                    if (vm.collectingBias) {
                        if (vm.biasStartNs == 0L) vm.biasStartNs = tsNs
                        vm.biasSum += rawOmega
                        vm.biasSamples++
                        if (tsNs - vm.biasStartNs >= 1_000_000_000L && vm.biasSamples > 10) {
                            engine.gyroBias = vm.biasSum / vm.biasSamples.toDouble()
                            vm.collectingBias = false
                            vm.biasCalFlow.value = BiasCalUiState(
                                calibrating = false,
                                sampleCount = vm.biasSamples
                            )
                        }
                    }

                    val prev = vm.lastTsNs
                    vm.lastTsNs = tsNs
                    if (prev > 0L && tsNs > prev) {
                        val dtSec = ((tsNs - prev) * 1e-9).coerceIn(0.0, 0.05)
                        val updated = engine.step(rawOmega, dtSec)

                        if (tsNs - vm.lastTrailEmitNs >= 25_000_000L) {
                            vm.lastTrailEmitNs = tsNs
                            phiTrailBuffer.add(updated.phiLog / PI)
                        }

                        if (tsNs - vm.lastUiEmitNs >= 40_000_000L) {
                            vm.lastUiEmitNs = tsNs
                            vm.labStateFlow.value = updated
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
            vm.lastTsNs = 0L
            vm.labStateFlow.value = ManifoldLabState(gyroBias = engine.gyroBias)
        }
    }

    fun startBiasCalibration() {
        if (paused) {
            paused = false
            sensorHub.paused = false
        }
        synchronized(engine) {
            vm.lastTsNs = 0L
            vm.biasSum = Vec3.ZERO
            vm.biasSamples = 0
            vm.biasStartNs = 0L
            vm.collectingBias = true
            vm.biasCalFlow.value = BiasCalUiState(calibrating = true, sampleCount = 0)
        }
    }

    fun cancelBiasCalibrationIfActive() {
        synchronized(engine) {
            if (vm.collectingBias) {
                vm.collectingBias = false
                vm.biasCalFlow.value = BiasCalUiState(calibrating = false, sampleCount = vm.biasSamples)
            }
        }
    }

    val isLabTab = activeTab != Chapter2Tab.READ

    LaunchedEffect(isLabTab) {
        if (!isLabTab) cancelBiasCalibrationIfActive()
    }

    // Stream full-rate gyro only when on one of the interactive Lab tabs AND RESUMED
    BindSensorHubToLifecycle(
        sensorHub = sensorHub,
        enabled = isLabTab,
        onBeforeStart = {
            synchronized(engine) { vm.lastTsNs = 0L }
        }
    )

    val sceneState = when (activeTab) {
        Chapter2Tab.EULER_VS_SO3 -> {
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

        Chapter2Tab.LIE_ALGEBRA_BALL -> {
            val phiScaled = labState.phiLog / PI
            val phiDotScaled = labState.phiDot / 8.0
            SceneState(
                bodyRotation = SO3.IDENTITY,
                showPrimaryBody = false,
                showGrid = true,
                showUnitSphere = true,
                showWorldAxes = true,
                vectors = listOf(
                    SceneVector(value = phiScaled, r = 0.13f, g = 0.83f, b = 0.93f, inBodyFrame = false),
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

        Chapter2Tab.CONING_DT -> {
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

        Chapter2Tab.READ -> SceneState()
    }

    val (activeFormula, activeColorHex) = when (activeTab) {
        Chapter2Tab.EULER_VS_SO3 ->
            """R_{k+1} = R_k\,\mathrm{Exp}(\boldsymbol{\omega}_k \Delta t) \quad\text{vs.}\quad [\dot{\phi},\dot{\theta},\dot{\psi}]^\top = M^{-1}(\phi,\theta)\,\boldsymbol{\omega}_B""" to "#38BDF8"
        Chapter2Tab.LIE_ALGEBRA_BALL ->
            """\boldsymbol{\phi} = \mathrm{Log}(R) = \theta\mathbf{u}, \qquad \dot{\boldsymbol{\phi}} = J_r^{-1}(\boldsymbol{\phi})\,\boldsymbol{\omega}_B""" to "#22D3EE"
        Chapter2Tab.CONING_DT ->
            """e_{\text{geo}} = \left\| R_{\text{coarse}} \boxminus R_{\text{fine}} \right\| = \left\| \mathrm{Log}(R_{\text{fine}}^\top R_{\text{coarse}}) \right\|""" to "#C084FC"
        Chapter2Tab.READ -> "" to "#38BDF8"
    }

    Scaffold(
        containerColor = LabColors.Background,
        topBar = {
            TopAppBar(
                title = {
                    Column {
                        Text("Ch 2: Rotations & SO(3)", fontSize = 16.sp, fontWeight = FontWeight.SemiBold)
                        Text(
                            text = when {
                                !isLabTab -> "Standalone Textbook • Tap derivations to expand"
                                paused -> "PAUSED — Drag to inspect 3D"
                                else -> "LIVE • Gyro ${"%.0f".format(Locale.US, sensorSnapshot.gyroHz)} Hz"
                            },
                            color = if (isLabTab && paused) LabColors.Accel else LabColors.TextSecondary,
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
                    if (isLabTab) {
                        IconButton(onClick = {
                            paused = !paused
                            sensorHub.paused = paused
                            if (paused) {
                                cancelBiasCalibrationIfActive()
                            } else {
                                synchronized(engine) { vm.lastTsNs = 0L }
                            }
                        }) {
                            Icon(
                                if (paused) Icons.Default.PlayArrow else LabIcons.Pause,
                                contentDescription = if (paused) "Resume" else "Pause",
                                tint = if (paused) LabColors.Accel else LabColors.TextPrimary
                            )
                        }
                        IconButton(onClick = { resetIntegrators() }) {
                            Icon(LabIcons.RestartAlt, contentDescription = "Zero Pose", tint = LabColors.TextPrimary)
                        }
                        IconButton(onClick = { renderer.camera.reset() }) {
                            Icon(Icons.Default.Refresh, contentDescription = "Reset Camera")
                        }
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
        ) {
            // Chapter Tab Bar: Read | Euler/SO(3) | π-Ball | Δt Coning
            Row(
                modifier = Modifier
                    .fillMaxWidth()
                    .background(LabColors.Surface)
                    .padding(horizontal = 12.dp, vertical = 8.dp)
                    .clip(RoundedCornerShape(10.dp))
                    .background(LabColors.Background)
                    .border(1.dp, LabColors.Border, RoundedCornerShape(10.dp))
                    .padding(3.dp),
                horizontalArrangement = Arrangement.spacedBy(3.dp)
            ) {
                Chapter2Tab.entries.forEach { tab ->
                    val selected = activeTab == tab
                    Box(
                        modifier = Modifier
                            .weight(1f)
                            .clip(RoundedCornerShape(7.dp))
                            .background(if (selected) LabColors.Accent else Color.Transparent)
                            .clickable { activeTab = tab }
                            .padding(horizontal = 4.dp, vertical = 10.dp),
                        contentAlignment = Alignment.Center
                    ) {
                        Text(
                            text = tab.label,
                            color = if (selected) LabColors.Background else LabColors.TextSecondary,
                            fontSize = 11.sp,
                            fontWeight = FontWeight.SemiBold,
                            maxLines = 1,
                            overflow = androidx.compose.ui.text.style.TextOverflow.Ellipsis
                        )
                    }
                }
            }

            Box(
                modifier = Modifier
                    .weight(1f)
                    .fillMaxWidth()
            ) {
                TextbookReaderView(
                    chapter = CHAPTER_2_TEXTBOOK,
                    onOpenLab = { key ->
                        when (key) {
                            "euler" -> {
                                resetIntegrators()
                                activeTab = Chapter2Tab.EULER_VS_SO3
                            }
                            "pi_ball" -> {
                                resetIntegrators()
                                activeTab = Chapter2Tab.LIE_ALGEBRA_BALL
                            }
                            "coning" -> {
                                decimationSlider = 50f
                                synchronized(engine) { engine.decimationFactor = 50 }
                                resetIntegrators()
                                activeTab = Chapter2Tab.CONING_DT
                            }
                        }
                    },
                    visible = activeTab == Chapter2Tab.READ,
                    modifier = Modifier.fillMaxSize()
                )

                if (activeTab != Chapter2Tab.READ) {
                    Column(
                        modifier = Modifier
                            .fillMaxSize()
                            .padding(horizontal = 14.dp, vertical = 10.dp),
                        verticalArrangement = Arrangement.spacedBy(10.dp)
                    ) {
                        // Pinned 3D OpenGL ES 3.0 Viewport (outside scroll to prevent SurfaceView clip bleed)
                        Box(
                            modifier = Modifier
                                .fillMaxWidth()
                                .height(255.dp)
                                .clip(RoundedCornerShape(16.dp))
                                .border(1.dp, LabColors.Border, RoundedCornerShape(16.dp))
                        ) {
                            Viewport3D(
                                sceneState = sceneState,
                                renderer = renderer,
                                modifier = Modifier.fillMaxSize()
                            )

                            if (activeTab != Chapter2Tab.LIE_ALGEBRA_BALL) {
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

                            if (activeTab == Chapter2Tab.EULER_VS_SO3 && labState.nearGimbalLock) {
                                Text(
                                    text = "GIMBAL LOCK! sec(θ) = ${"%.1f".format(Locale.US, labState.secPitch)}×",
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

                            Row(
                                modifier = Modifier
                                    .align(Alignment.BottomStart)
                                    .padding(10.dp)
                                    .background(LabColors.Background.copy(alpha = 0.78f), RoundedCornerShape(8.dp))
                                    .padding(horizontal = 8.dp, vertical = 4.dp),
                                horizontalArrangement = Arrangement.spacedBy(10.dp)
                            ) {
                                when (activeTab) {
                                    Chapter2Tab.EULER_VS_SO3 -> {
                                        Text("■ SO(3) Exp", color = LabColors.Accent, fontSize = 10.5.sp, fontWeight = FontWeight.Bold)
                                        Text("■ Euler ZYX", color = if (labState.nearGimbalLock) LabColors.Danger else LabColors.Accel, fontSize = 10.5.sp, fontWeight = FontWeight.Bold)
                                    }
                                    Chapter2Tab.LIE_ALGEBRA_BALL -> {
                                        Text("→ φ = log(R)", color = LabColors.Gyro, fontSize = 10.5.sp, fontWeight = FontWeight.Bold)
                                        Text("→ φ̇ = Jr⁻¹ω", color = LabColors.Accel, fontSize = 10.5.sp, fontWeight = FontWeight.Bold)
                                    }
                                    Chapter2Tab.CONING_DT -> {
                                        Text("■ Full-Rate SO(3)", color = LabColors.Accent, fontSize = 10.5.sp, fontWeight = FontWeight.Bold)
                                        Text("■ Coarse Δt SO(3)", color = LabColors.Mag, fontSize = 10.5.sp, fontWeight = FontWeight.Bold)
                                    }
                                    Chapter2Tab.READ -> Unit
                                }
                            }
                        }

                        // Scrollable Equation Strip + Telemetry & Interactive Controls below pinned 3D viewport
                        Column(
                            modifier = Modifier
                                .weight(1f)
                                .verticalScroll(rememberScrollState()),
                            verticalArrangement = Arrangement.spacedBy(10.dp)
                        ) {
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
                                when (activeTab) {
                                    Chapter2Tab.EULER_VS_SO3 -> EulerComparisonPanel(labState)
                                    Chapter2Tab.LIE_ALGEBRA_BALL -> LieAlgebraBallPanel(labState)
                                    Chapter2Tab.CONING_DT -> ConingDecimationPanel(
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
                                    Chapter2Tab.READ -> Unit
                                }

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
                                        text = "Active gyro bias b_g = (${"%+.4f".format(Locale.US, labState.gyroBias.x)}, ${"%+.4f".format(Locale.US, labState.gyroBias.y)}, ${"%+.4f".format(Locale.US, labState.gyroBias.z)}) rad/s",
                                        color = LabColors.TextSecondary,
                                        fontSize = 10.5.sp,
                                        fontFamily = FontFamily.Monospace
                                    )
                                }
                            }

                            Spacer(modifier = Modifier.height(14.dp))
                        }
                    }
                }
            }
        }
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
        MetricBox("Geodesic Err", "${"%.2f".format(Locale.US, errDeg)}°", errColor)
        MetricBox("|sec θ|", "${"%.2f".format(Locale.US, state.secPitch)}×", secColor)
        MetricBox("‖RᵀR − I‖", "%.1e".format(Locale.US, state.orthogonalityError), LabColors.Accent)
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
        Text("%+.1f°".format(Locale.US, r), color = LabColors.TextPrimary, fontSize = 11.5.sp, fontFamily = FontFamily.Monospace, modifier = Modifier.weight(1f))
        Text("%+.1f°".format(Locale.US, p), color = LabColors.TextPrimary, fontSize = 11.5.sp, fontFamily = FontFamily.Monospace, modifier = Modifier.weight(1f))
        Text("%+.1f°".format(Locale.US, y), color = LabColors.TextPrimary, fontSize = 11.5.sp, fontFamily = FontFamily.Monospace, modifier = Modifier.weight(1f))
    }
}

@Composable
private fun LieAlgebraBallPanel(state: ManifoldLabState) {
    val deg = 180.0 / PI
    val thetaDeg = state.phiLog.norm() * deg
    val axis = state.phiLog.normalized()
    val jacDiff = (state.phiDot - state.omegaCorrected).norm()

    Row(
        modifier = Modifier.fillMaxWidth(),
        horizontalArrangement = Arrangement.SpaceBetween
    ) {
        MetricBox("θ = ‖φ‖", "${"%.1f".format(Locale.US, thetaDeg)}°", LabColors.Gyro)
        MetricBox("π-Jumps", "${state.antipodalJumpCount}", LabColors.Accel)
        MetricBox("‖φ̇ − ω‖", "${"%.2f".format(Locale.US, jacDiff)} r/s", LabColors.Mag)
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
            text = "φ = log(R) = (${"%+.3f".format(Locale.US, state.phiLog.x)}, ${"%+.3f".format(Locale.US, state.phiLog.y)}, ${"%+.3f".format(Locale.US, state.phiLog.z)}) rad",
            color = LabColors.Gyro,
            fontSize = 11.5.sp,
            fontFamily = FontFamily.Monospace
        )
        Text(
            text = "Axis u     = (${"%+.2f".format(Locale.US, axis.x)}, ${"%+.2f".format(Locale.US, axis.y)}, ${"%+.2f".format(Locale.US, axis.z)})",
            color = LabColors.TextSecondary,
            fontSize = 11.5.sp,
            fontFamily = FontFamily.Monospace
        )
        Text(
            text = "φ̇ = Jr⁻¹ω  = (${"%+.2f".format(Locale.US, state.phiDot.x)}, ${"%+.2f".format(Locale.US, state.phiDot.y)}, ${"%+.2f".format(Locale.US, state.phiDot.z)}) rad/s",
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
        MetricBox("Coning Err", "${"%.2f".format(Locale.US, errDeg)}°", errColor)
        MetricBox("Step ΔT", "${"%.0f".format(Locale.US, state.coarseWindowMs)} ms", LabColors.Mag)
        MetricBox("Coarse Rate", "${"%.1f".format(Locale.US, effectiveHz)} Hz", LabColors.Accent)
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
