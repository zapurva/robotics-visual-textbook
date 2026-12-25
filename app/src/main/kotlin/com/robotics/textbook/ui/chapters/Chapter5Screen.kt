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
import androidx.compose.material.icons.filled.PlayArrow
import androidx.compose.material.icons.filled.Refresh
import androidx.compose.material3.Button
import androidx.compose.material3.ButtonDefaults
import androidx.compose.material3.Icon
import androidx.compose.material3.IconButton
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.Slider
import androidx.compose.material3.SliderDefaults
import androidx.compose.material3.Switch
import androidx.compose.material3.SwitchDefaults
import androidx.compose.material3.Text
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
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.style.TextOverflow
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import androidx.lifecycle.viewmodel.compose.viewModel
import com.robotics.textbook.gl.GlSceneRenderer
import com.robotics.textbook.gl.SceneBody
import com.robotics.textbook.gl.SceneState
import com.robotics.textbook.gl.SceneTrail
import com.robotics.textbook.gl.Viewport3D
import com.robotics.textbook.math.SO3
import com.robotics.textbook.math.StaticAttitudeSolver
import com.robotics.textbook.math.Vec3
import com.robotics.textbook.sensors.BindSensorHubToLifecycle
import com.robotics.textbook.sensors.ImuSensorChannel
import com.robotics.textbook.sensors.ImuSensorHub
import com.robotics.textbook.ui.components.ChapterLabShell
import com.robotics.textbook.ui.components.LatexFormulaCard
import com.robotics.textbook.ui.components.MetricReadoutItem
import com.robotics.textbook.ui.components.MetricReadoutRow
import com.robotics.textbook.ui.components.PillToggle
import com.robotics.textbook.ui.components.PillToggleBar
import com.robotics.textbook.ui.components.SensorAvailabilityBanner
import com.robotics.textbook.ui.components.ViewportOverlayContainer
import com.robotics.textbook.ui.theme.LabColors
import com.robotics.textbook.ui.theme.LabIcons
import kotlin.math.PI
import kotlin.math.atan2
import kotlin.math.pow
import java.util.Locale

private enum class Chapter5Tab(val label: String) {
    READ("Read"),
    FILTER_ARENA("Filter Arena"),
    QR_COV("Q/R & Cov")
}

private enum class Challenger(val label: String) {
    MAHONY("Mahony"),
    PURE_GYRO("Pure Gyro"),
    STATIC_WAHBA("Wahba"),
    ANDROID_OS("Android OS")
}

/**
 * Computes the shortest-arc tilt rotation R_WB aligning body specific force [accel]
 * with world +Z (ENU Up), leaving yaw anchored at 0 when no magnetometer is available.
 */
private fun tiltOnlyRotationFromAccel(accel: Vec3): SO3 {
    val norm = accel.norm()
    if (norm < 1e-6) return SO3.IDENTITY
    val fHat = accel / norm
    val axis = fHat cross Vec3.UNIT_Z
    val sinAlpha = axis.norm()
    val cosAlpha = fHat dot Vec3.UNIT_Z
    return if (sinAlpha < 1e-8) {
        if (cosAlpha >= 0.0) SO3.IDENTITY else SO3.exp(Vec3(PI, 0.0, 0.0))
    } else {
        val alpha = atan2(sinAlpha, cosAlpha)
        SO3.exp(axis * (alpha / sinAlpha))
    }
}

@Composable
fun Chapter5Screen(
    onBack: () -> Unit,
    vm: Chapter5LabViewModel = viewModel()
) {
    val context = LocalContext.current
    val renderer = remember { GlSceneRenderer() }

    var activeTab by rememberSaveable { mutableStateOf(Chapter5Tab.READ) }
    var overlay by rememberSaveable { mutableStateOf(false) }
    var paused by remember { mutableStateOf(false) }
    var challenger by rememberSaveable { mutableStateOf(Challenger.MAHONY) }

    // Interactive Filter Tuning & Observability Controls
    var accelGateEnabled by rememberSaveable { mutableStateOf(true) }
    var magYawOnly by rememberSaveable { mutableStateOf(false) }
    var injectBias by rememberSaveable { mutableStateOf(false) }
    // Log10 sliders: Q gyro sigma in [0.005..0.25], R meas sigma in [0.02..0.80]
    var qLogSlider by rememberSaveable { mutableFloatStateOf(-1.6f) } // ~0.025 rad/sqrt(s)
    var rLogSlider by rememberSaveable { mutableFloatStateOf(-0.92f) } // ~0.12

    val filterLock = vm.filterLock
    val ekf = vm.ekf
    val mahony = vm.mahony
    val pureGyro = vm.pureGyro
    val labState by vm.stateFlow.collectAsState()

    fun emitFusionStateLocked() {
        val staticR = if (vm.hasRealAccel && vm.hasRealMag && vm.latestMag.norm() > 10.0) {
            StaticAttitudeSolver.solveWahbaSvd(
                vm.latestAccel,
                vm.latestMag,
                vm.refDipRad
            ).rotation
        } else if (vm.hasRealAccel && vm.latestAccel.norm() > 5.0) {
            tiltOnlyRotationFromAccel(vm.latestAccel)
        } else {
            SO3.IDENTITY
        }
        vm.stateFlow.value = FusionLabState(
            rEkf = ekf.rotation,
            rMahony = mahony.rotation,
            rGyro = pureGyro.rotation,
            rStatic = staticR,
            ekfBias = ekf.gyroBias,
            mahonyBias = mahony.gyroBias,
            sigmasDeg = ekf.worldAttitudeSigmasDeg(),
            upEllipse = ekf.uncertaintyEllipseOnSphere(Vec3.UNIT_Z, sphereRadius = 1.04, sigmaScale = 3.0),
            fwdEllipse = ekf.uncertaintyEllipseOnSphere(Vec3.UNIT_Y, sphereRadius = 1.04, sigmaScale = 3.0),
            accelInnov = ekf.lastAccelInnovation,
            magInnov = ekf.lastMagInnovation,
            accelGated = ekf.accelGatedOut,
            magFallbackActive = !vm.hasMagHardware || vm.magFallbackTriggered
        )
    }

    val sensorHub = remember {
        ImuSensorHub(
            context = context,
            samplingDelay = SensorManager.SENSOR_DELAY_FASTEST,
            enabledChannels = ImuSensorChannel.entries.toSet(),
            recordHistory = false,
            onAccelSample = { tsNs, accel ->
                synchronized(filterLock) {
                    vm.latestAccel = accel
                    vm.hasRealAccel = true
                    if (vm.firstAccelNs == 0L) vm.firstAccelNs = tsNs

                    if (!vm.initialized && accel.norm() > 5.0) {
                        val noMagHardware = !vm.hasMagHardware
                        val magTimedOut = (tsNs - vm.firstAccelNs) >= 500_000_000L
                        if (noMagHardware || magTimedOut) {
                            val initR = tiltOnlyRotationFromAccel(accel)
                            ekf.useMagnetometer = false
                            mahony.useMagnetometer = false
                            ekf.reset(initialRotation = initR, initAttitudeSigmaRad = 0.12, initBiasSigmaRadPerSec = 0.06)
                            mahony.reset(initialRotation = initR)
                            pureGyro.reset(initR)
                            vm.lastAccelUpdateNs = tsNs
                            vm.magFallbackTriggered = true
                            vm.initialized = true
                            emitFusionStateLocked()
                        }
                    } else if (vm.initialized) {
                        // Decimate accelerometer updates to ~50 Hz and pass actual dtSec so
                        // continuous-time filter bandwidth matches across 50 Hz and 400 Hz phones.
                        val elapsedNs = tsNs - vm.lastAccelUpdateNs
                        if (vm.lastAccelUpdateNs == 0L || elapsedNs >= 20_000_000L) {
                            val dtAccel = if (vm.lastAccelUpdateNs > 0L && elapsedNs > 0L) {
                                (elapsedNs * 1e-9).coerceIn(0.005, 0.2)
                            } else {
                                0.02
                            }
                            vm.lastAccelUpdateNs = tsNs
                            ekf.updateAccelerometer(accel, dtSec = dtAccel)
                        }
                    }
                }
            },
            onMagSample = { _, mag ->
                synchronized(filterLock) {
                    vm.latestMag = mag
                    vm.hasRealMag = true
                    if (!vm.initialized &&
                        vm.hasRealAccel &&
                        vm.latestAccel.norm() > 5.0 &&
                        mag.norm() > 10.0
                    ) {
                        vm.refDipRad = StaticAttitudeSolver.estimateDipAngleRad(vm.latestAccel, mag)
                        val initR = StaticAttitudeSolver.solveWahbaSvd(vm.latestAccel, mag, vm.refDipRad).rotation
                        ekf.reset(initialRotation = initR, initAttitudeSigmaRad = 0.12, initBiasSigmaRadPerSec = 0.06)
                        mahony.reset(initialRotation = initR)
                        pureGyro.reset(initR)
                        vm.lastAccelUpdateNs = 0L
                        vm.magFallbackTriggered = false
                        vm.initialized = true
                        emitFusionStateLocked()
                    } else if (vm.initialized) {
                        if (vm.magFallbackTriggered &&
                            vm.hasRealAccel &&
                            vm.latestAccel.norm() > 5.0 &&
                            mag.norm() > 10.0
                        ) {
                            vm.refDipRad = StaticAttitudeSolver.estimateDipAngleRad(vm.latestAccel, mag)
                            vm.magFallbackTriggered = false
                        }
                        ekf.updateMagnetometer(mag, vm.refDipRad)
                    }
                }
            },
            onGyroSample = { tsNs, rawOmega ->
                synchronized(filterLock) {
                    val prev = vm.lastGyroNs
                    vm.lastGyroNs = tsNs
                    if (vm.initialized && prev > 0L && tsNs > prev) {
                        val dt = ((tsNs - prev) * 1e-9).coerceIn(0.0, 0.05)
                        val omegaInput = if (vm.syntheticBiasActive) {
                            rawOmega + Vec3(0.15, -0.10, 0.12)
                        } else {
                            rawOmega
                        }

                        ekf.predict(omegaInput, dt)
                        mahony.step(omegaInput, vm.latestAccel, vm.latestMag, vm.refDipRad, dt)
                        pureGyro.step(omegaInput, dt)

                        if (tsNs - vm.lastEmitNs >= 40_000_000L) {
                            vm.lastEmitNs = tsNs
                            emitFusionStateLocked()
                        }
                    }
                }
            }
        )
    }

    var magEnabled by rememberSaveable { mutableStateOf(sensorHub.hasMag) }
    LaunchedEffect(labState.magFallbackActive) {
        if (labState.magFallbackActive) {
            magEnabled = false
        }
    }

    val snapshot by sensorHub.snapshot.collectAsState()
    val isLabTab = activeTab != Chapter5Tab.READ

    BindSensorHubToLifecycle(
        sensorHub = sensorHub,
        enabled = isLabTab,
        onBeforeStart = {
            synchronized(filterLock) {
                vm.lastGyroNs = 0L
                vm.lastAccelUpdateNs = 0L
            }
        }
    )

    fun resetAllFilters() {
        synchronized(filterLock) {
            val initR = if (vm.hasRealAccel && vm.hasRealMag &&
                vm.latestAccel.norm() > 5.0 && vm.latestMag.norm() > 10.0
            ) {
                vm.refDipRad = StaticAttitudeSolver.estimateDipAngleRad(vm.latestAccel, vm.latestMag)
                StaticAttitudeSolver.solveWahbaSvd(vm.latestAccel, vm.latestMag, vm.refDipRad).rotation
            } else if (vm.hasRealAccel && vm.latestAccel.norm() > 5.0) {
                tiltOnlyRotationFromAccel(vm.latestAccel)
            } else {
                SO3.IDENTITY
            }
            ekf.reset(initialRotation = initR, initAttitudeSigmaRad = 0.12, initBiasSigmaRadPerSec = 0.06)
            mahony.reset(initialRotation = initR)
            pureGyro.reset(initR)
            vm.lastGyroNs = 0L
            vm.lastAccelUpdateNs = 0L
            vm.initialized = true
            emitFusionStateLocked()
        }
    }

    // Apply live tuning parameters off-composition so sensor thread never blocks Compose layout
    val qSigma = 10.0.pow(qLogSlider.toDouble())
    val rSigma = 10.0.pow(rLogSlider.toDouble())
    LaunchedEffect(qSigma, rSigma, magEnabled, magYawOnly, accelGateEnabled, injectBias, labState.magFallbackActive, sensorHub.hasMag) {
        vm.hasMagHardware = sensorHub.hasMag
        synchronized(filterLock) {
            ekf.gyroNoiseSigma = qSigma
            ekf.accelMeasSigma = rSigma
            ekf.magMeasSigma = (rSigma * 1.6).coerceAtLeast(0.03)
            val effectiveMag = magEnabled && sensorHub.hasMag && !vm.magFallbackTriggered
            ekf.useMagnetometer = effectiveMag
            ekf.magYawOnly = magYawOnly
            ekf.accelGateEnabled = accelGateEnabled
            mahony.useMagnetometer = effectiveMag
            mahony.magYawOnly = magYawOnly
            vm.syntheticBiasActive = injectBias
        }
    }

    val challengerRot = when (challenger) {
        Challenger.MAHONY -> labState.rMahony
        Challenger.PURE_GYRO -> labState.rGyro
        Challenger.STATIC_WAHBA -> labState.rStatic
        Challenger.ANDROID_OS -> snapshot.worldRotation
    }

    val sceneState = when (activeTab) {
        Chapter5Tab.FILTER_ARENA -> {
            val leftOff = if (overlay) Vec3.ZERO else Vec3(-0.78, 0.0, 0.0)
            val rightOff = if (overlay) Vec3.ZERO else Vec3(0.78, 0.0, 0.0)
            SceneState(
                bodyRotation = labState.rEkf,
                showPrimaryBody = true,
                primaryOffset = leftOff,
                secondaryBodies = listOf(
                    SceneBody(
                        rotation = challengerRot,
                        offset = rightOff,
                        wireframeR = 0.98f,
                        wireframeG = 0.75f,
                        wireframeB = 0.14f,
                        wireframeOnly = overlay,
                        drawAxes = true
                    )
                ),
                showGrid = true,
                showUnitSphere = false,
                showWorldAxes = true
            )
        }

        Chapter5Tab.QR_COV -> SceneState(
            bodyRotation = labState.rEkf,
            showPrimaryBody = true,
            primaryOffset = Vec3.ZERO,
            showGrid = true,
            showUnitSphere = true,
            showWorldAxes = true,
            trails = listOf(
                // Emerald 3-sigma tilt uncertainty cone around +Z (Up) — uniform alpha (no seam)
                SceneTrail(labState.upEllipse, 0.06f, 0.73f, 0.51f, breakJumpThreshold = 10.0, fadeAlongTrail = false),
                // Amber 3-sigma heading uncertainty cone around +Y (Forward) — uniform alpha (no seam)
                SceneTrail(labState.fwdEllipse, 0.98f, 0.75f, 0.14f, breakJumpThreshold = 10.0, fadeAlongTrail = false)
            )
        )

        Chapter5Tab.READ -> SceneState()
    }

    ChapterLabShell(
        title = "Ch 5: Filtering on Manifolds",
        subtitle = when {
            !isLabTab -> "Standalone Textbook • Track 1 Finale"
            paused -> "PAUSED — Drag to inspect 3D"
            else -> "LIVE • ES-EKF ${"%.0f".format(Locale.US, snapshot.gyroHz)} Hz"
        },
        subtitleColor = if (isLabTab && paused) LabColors.Accel else LabColors.TextSecondary,
        onBack = onBack,
        tabLabels = Chapter5Tab.entries.map { it.label },
        selectedTabIndex = activeTab.ordinal,
        onSelectTab = { activeTab = Chapter5Tab.entries[it] },
        chapter = CHAPTER_5_TEXTBOOK,
        onOpenLab = { key ->
            when (key) {
                "arena" -> activeTab = Chapter5Tab.FILTER_ARENA
                "cov_lab" -> activeTab = Chapter5Tab.QR_COV
            }
        },
        isReadTab = !isLabTab,
        topBarActions = {
            if (isLabTab) {
                IconButton(onClick = {
                    paused = !paused
                    sensorHub.paused = paused
                    if (!paused) {
                        synchronized(filterLock) {
                            vm.lastGyroNs = 0L
                            vm.lastAccelUpdateNs = 0L
                        }
                    }
                }) {
                    Icon(
                        if (paused) Icons.Default.PlayArrow else LabIcons.Pause,
                        contentDescription = if (paused) "Resume" else "Pause",
                        tint = if (paused) LabColors.Accel else LabColors.TextPrimary
                    )
                }
                IconButton(onClick = { resetAllFilters() }) {
                    Icon(LabIcons.RestartAlt, contentDescription = "Reset Filters")
                }
                IconButton(onClick = { renderer.camera.reset() }) {
                    Icon(Icons.Default.Refresh, contentDescription = "Reset Camera")
                }
            }
        }
    ) {
        Column(
            modifier = Modifier
                .fillMaxSize()
                .padding(horizontal = 14.dp, vertical = 10.dp),
            verticalArrangement = Arrangement.spacedBy(10.dp)
        ) {
            if (!sensorHub.hasMag || labState.magFallbackActive) {
                SensorAvailabilityBanner(
                    message = "No magnetometer detected — running gravity-only tilt estimation (yaw unobservable)."
                )
            }

            // Pinned 3D OpenGL ES 3.0 Viewport (outside scroll to prevent SurfaceView clip bleed)
            ViewportOverlayContainer {
                Viewport3D(sceneState = sceneState, renderer = renderer, modifier = Modifier.fillMaxSize())

                if (activeTab == Chapter5Tab.FILTER_ARENA) {
                    PillToggleBar(modifier = Modifier.align(Alignment.TopStart)) {
                        PillToggle("Side-by-Side", !overlay) { overlay = false }
                        PillToggle("Overlay", overlay) { overlay = true }
                    }
                } else {
                    Text(
                        text = if (magEnabled) "OBSERVABLE (3 DOF)" else "YAW UNOBSERVABLE!",
                        color = if (magEnabled) LabColors.Success else LabColors.Danger,
                        fontSize = 10.5.sp,
                        fontWeight = FontWeight.Bold,
                        fontFamily = FontFamily.Monospace,
                        modifier = Modifier
                            .align(Alignment.TopStart)
                            .padding(10.dp)
                            .background(LabColors.Surface.copy(alpha = 0.9f), RoundedCornerShape(8.dp))
                            .padding(horizontal = 8.dp, vertical = 4.dp)
                    )
                }

                if (labState.accelGated) {
                    Text(
                        text = "ACCEL SHOCK GATED",
                        color = LabColors.Background,
                        fontSize = 10.5.sp,
                        fontWeight = FontWeight.Bold,
                        fontFamily = FontFamily.Monospace,
                        modifier = Modifier
                            .align(Alignment.TopEnd)
                            .padding(10.dp)
                            .background(LabColors.Accel.copy(alpha = 0.95f), RoundedCornerShape(8.dp))
                            .padding(horizontal = 8.dp, vertical = 4.dp)
                    )
                }

                // Bottom-left Legend
                Row(
                    modifier = Modifier
                        .align(Alignment.BottomStart)
                        .padding(10.dp)
                        .background(LabColors.Background.copy(alpha = 0.78f), RoundedCornerShape(8.dp))
                        .padding(horizontal = 8.dp, vertical = 4.dp),
                    horizontalArrangement = Arrangement.spacedBy(10.dp)
                ) {
                    if (activeTab == Chapter5Tab.FILTER_ARENA) {
                        Text("■ ES-EKF (6-DOF)", color = LabColors.Accent, fontSize = 10.5.sp, fontWeight = FontWeight.Bold)
                        Text("■ ${challenger.label}", color = LabColors.Accel, fontSize = 10.5.sp, fontWeight = FontWeight.Bold)
                    } else {
                        Text("◯ Body +Z 3σ", color = LabColors.Success, fontSize = 10.5.sp, fontWeight = FontWeight.Bold)
                        Text("◯ Body +Y 3σ", color = LabColors.Accel, fontSize = 10.5.sp, fontWeight = FontWeight.Bold)
                    }
                }
            }

            // Scrollable Formula Strip + Telemetry & Interactive Controls below pinned 3D viewport
            Column(
                modifier = Modifier
                    .weight(1f)
                    .verticalScroll(rememberScrollState()),
                verticalArrangement = Arrangement.spacedBy(10.dp)
            ) {
                val (activeFormula, activeAccent) = if (activeTab == Chapter5Tab.FILTER_ARENA) {
                    """\hat{R} \leftarrow \hat{R}\boxplus \delta\hat{\boldsymbol{\theta}}, \quad \delta\hat{\mathbf{x}} = K(\mathbf{z} - \hat{R}^\top \hat{\mathbf{r}}), \quad \hat{\mathbf{b}}_g \leftarrow \hat{\mathbf{b}}_g + \delta\hat{\mathbf{b}}_g""" to "#38BDF8"
                } else {
                    """P \leftarrow F_x P F_x^\top + Q_d, \quad H_a = \begin{bmatrix}[\hat{\mathbf{v}}_a]_\times & \mathbf{0}\end{bmatrix} \implies \text{yaw} \in \ker(H_a)""" to "#FBBF24"
                }
                LatexFormulaCard(latex = activeFormula, accentHex = activeAccent)

                // Telemetry & Interactive Controls Card
                Column(
                    modifier = Modifier
                        .fillMaxWidth()
                        .background(LabColors.Surface, RoundedCornerShape(14.dp))
                        .border(1.dp, LabColors.Border, RoundedCornerShape(14.dp))
                        .padding(14.dp),
                    verticalArrangement = Arrangement.spacedBy(12.dp)
                ) {
                    if (activeTab == Chapter5Tab.FILTER_ARENA) {
                        val splitDeg = StaticAttitudeSolver.radToDeg((challengerRot boxminus labState.rEkf).norm())

                        // Challenger selector pills
                        Column(verticalArrangement = Arrangement.spacedBy(6.dp)) {
                            Text("Compare ES-EKF Against:", color = LabColors.TextSecondary, fontSize = 11.5.sp)
                            Row(
                                modifier = Modifier.fillMaxWidth(),
                                horizontalArrangement = Arrangement.spacedBy(5.dp)
                            ) {
                                Challenger.entries.forEach { c ->
                                    val sel = challenger == c
                                    Box(
                                        modifier = Modifier
                                            .weight(1f)
                                            .clip(RoundedCornerShape(8.dp))
                                            .background(if (sel) LabColors.Accel.copy(alpha = 0.2f) else LabColors.Background)
                                            .border(1.dp, if (sel) LabColors.Accel else LabColors.Border, RoundedCornerShape(8.dp))
                                            .clickable { challenger = c }
                                            .padding(horizontal = 3.dp, vertical = 10.dp),
                                        contentAlignment = Alignment.Center
                                    ) {
                                        Text(
                                            text = c.label,
                                            color = if (sel) LabColors.Accel else LabColors.TextSecondary,
                                            fontSize = 10.5.sp,
                                            fontWeight = FontWeight.SemiBold,
                                            maxLines = 1,
                                            overflow = TextOverflow.Ellipsis
                                        )
                                    }
                                }
                            }
                        }

                        MetricReadoutRow {
                            MetricReadoutItem("Split Angle", "${"%.2f".format(Locale.US, splitDeg)}°", if (splitDeg > 8.0) LabColors.Accel else LabColors.Success)
                            MetricReadoutItem("Accel Innov", "${"%.3f".format(Locale.US, labState.accelInnov)}", LabColors.Gyro)
                            MetricReadoutItem("Mag Innov", "${"%.3f".format(Locale.US, labState.magInnov)}", LabColors.Mag)
                        }

                        // Online Gyro Bias Estimation Readout
                        Column(
                            modifier = Modifier
                                .fillMaxWidth()
                                .background(LabColors.Background, RoundedCornerShape(10.dp))
                                .border(1.dp, LabColors.Border, RoundedCornerShape(10.dp))
                                .padding(10.dp),
                            verticalArrangement = Arrangement.spacedBy(4.dp)
                        ) {
                            Text(
                                text = if (injectBias) "Injected Synthetic Bias = (+0.150, −0.100, +0.120) rad/s" else "Online Bias Estimates (rad/s)",
                                color = if (injectBias) LabColors.Danger else LabColors.Accent,
                                fontSize = 11.sp,
                                fontWeight = FontWeight.SemiBold
                            )
                            Text(
                                text = "ES-EKF b̂_g = (${"%+.3f".format(Locale.US, labState.ekfBias.x)}, ${"%+.3f".format(Locale.US, labState.ekfBias.y)}, ${"%+.3f".format(Locale.US, labState.ekfBias.z)})",
                                color = LabColors.Accent,
                                fontSize = 11.sp,
                                fontFamily = FontFamily.Monospace
                            )
                            Text(
                                text = "Mahony b̂_g = (${"%+.3f".format(Locale.US, labState.mahonyBias.x)}, ${"%+.3f".format(Locale.US, labState.mahonyBias.y)}, ${"%+.3f".format(Locale.US, labState.mahonyBias.z)})",
                                color = LabColors.Accel,
                                fontSize = 11.sp,
                                fontFamily = FontFamily.Monospace
                            )
                        }

                        Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                            Button(
                                onClick = { injectBias = !injectBias },
                                modifier = Modifier.weight(1f),
                                shape = RoundedCornerShape(10.dp),
                                colors = ButtonDefaults.buttonColors(
                                    containerColor = if (injectBias) LabColors.Danger else LabColors.SurfaceVariant,
                                    contentColor = LabColors.TextPrimary
                                )
                            ) {
                                Text(
                                    text = if (injectBias) "Stop Fake Bias" else "Inject +0.15 Bias",
                                    fontSize = 12.sp,
                                    fontWeight = FontWeight.SemiBold
                                )
                            }
                            OutlinedButton(onClick = { resetAllFilters() }, shape = RoundedCornerShape(10.dp)) {
                                Text("Reset", fontSize = 12.sp, color = LabColors.Accent)
                            }
                        }
                    } else {
                        // Tab 3: Q/R Tuning & Observability (World-ENU Adjoint tangent 3σ)
                        val tiltE3 = labState.sigmasDeg.x * 3.0
                        val tiltN3 = labState.sigmasDeg.y * 3.0
                        val yaw3 = labState.sigmasDeg.z * 3.0

                        MetricReadoutRow {
                            MetricReadoutItem("Tilt-E 3σ", "${"%.1f".format(Locale.US, tiltE3)}°", LabColors.Success)
                            MetricReadoutItem("Tilt-N 3σ", "${"%.1f".format(Locale.US, tiltN3)}°", LabColors.Success)
                            MetricReadoutItem(
                                "Yaw 3σ",
                                "${"%.1f".format(Locale.US, yaw3)}°",
                                if (!magEnabled && yaw3 > 12.0) LabColors.Danger else LabColors.Accel
                            )
                        }

                        // Observability, Tilt-Decoupled Mag & Shock Gate Switches
                        Row(
                            modifier = Modifier
                                .fillMaxWidth()
                                .background(LabColors.Background, RoundedCornerShape(10.dp))
                                .border(1.dp, LabColors.Border, RoundedCornerShape(10.dp))
                                .padding(horizontal = 12.dp, vertical = 6.dp),
                            horizontalArrangement = Arrangement.SpaceBetween,
                            verticalAlignment = Alignment.CenterVertically
                        ) {
                            Column(modifier = Modifier.weight(1f)) {
                                Text("Magnetometer Updates", color = LabColors.TextPrimary, fontSize = 12.5.sp, fontWeight = FontWeight.SemiBold)
                                Text(
                                    text = if (magEnabled) "Anchors yaw — all 3 axes observable" else "OFF: watch Yaw 3σ fan out unbounded!",
                                    color = if (magEnabled) LabColors.TextSecondary else LabColors.Danger,
                                    fontSize = 11.sp
                                )
                            }
                            Switch(
                                checked = magEnabled,
                                onCheckedChange = { magEnabled = it },
                                colors = SwitchDefaults.colors(checkedTrackColor = LabColors.Accent)
                            )
                        }

                        Row(
                            modifier = Modifier
                                .fillMaxWidth()
                                .background(LabColors.Background, RoundedCornerShape(10.dp))
                                .border(1.dp, LabColors.Border, RoundedCornerShape(10.dp))
                                .padding(horizontal = 12.dp, vertical = 6.dp),
                            horizontalArrangement = Arrangement.SpaceBetween,
                            verticalAlignment = Alignment.CenterVertically
                        ) {
                            Column(modifier = Modifier.weight(1f)) {
                                Text("Yaw-Only Mag (Tilt-Decoupled)", color = LabColors.TextPrimary, fontSize = 12.5.sp, fontWeight = FontWeight.SemiBold)
                                Text(
                                    text = if (magYawOnly) "1D ENU yaw update — mag dip cannot tilt Roll/Pitch" else "Full 3D vector update — mag dip couples into tilt",
                                    color = if (magYawOnly) LabColors.Mag else LabColors.TextSecondary,
                                    fontSize = 11.sp
                                )
                            }
                            Switch(
                                checked = magYawOnly,
                                onCheckedChange = { magYawOnly = it },
                                enabled = magEnabled,
                                colors = SwitchDefaults.colors(checkedTrackColor = LabColors.Mag)
                            )
                        }

                        Row(
                            modifier = Modifier
                                .fillMaxWidth()
                                .background(LabColors.Background, RoundedCornerShape(10.dp))
                                .border(1.dp, LabColors.Border, RoundedCornerShape(10.dp))
                                .padding(horizontal = 12.dp, vertical = 6.dp),
                            horizontalArrangement = Arrangement.SpaceBetween,
                            verticalAlignment = Alignment.CenterVertically
                        ) {
                            Column(modifier = Modifier.weight(1f)) {
                                Text("Accel Linear-Shock Gate", color = LabColors.TextPrimary, fontSize = 12.5.sp, fontWeight = FontWeight.SemiBold)
                                Text("Rejects accel update when |‖f‖ − g| > 1.8 m/s²", color = LabColors.TextSecondary, fontSize = 11.sp)
                            }
                            Switch(
                                checked = accelGateEnabled,
                                onCheckedChange = { accelGateEnabled = it },
                                colors = SwitchDefaults.colors(checkedTrackColor = LabColors.Success)
                            )
                        }

                        // Q and R noise sliders
                        Column(verticalArrangement = Arrangement.spacedBy(2.dp)) {
                            Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.SpaceBetween) {
                                Text("Process Noise Q (σ_g)", color = LabColors.TextSecondary, fontSize = 11.5.sp)
                                Text("${"%.3f".format(Locale.US, qSigma)} rad/√s", color = LabColors.Gyro, fontSize = 11.5.sp, fontFamily = FontFamily.Monospace)
                            }
                            Slider(
                                value = qLogSlider,
                                onValueChange = { qLogSlider = it },
                                valueRange = -2.3f..-0.6f,
                                colors = SliderDefaults.colors(thumbColor = LabColors.Gyro, activeTrackColor = LabColors.Gyro)
                            )
                        }

                        Column(verticalArrangement = Arrangement.spacedBy(2.dp)) {
                            Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.SpaceBetween) {
                                Text("Measurement Noise R (σ_meas)", color = LabColors.TextSecondary, fontSize = 11.5.sp)
                                Text("${"%.3f".format(Locale.US, rSigma)}", color = LabColors.Accel, fontSize = 11.5.sp, fontFamily = FontFamily.Monospace)
                            }
                            Slider(
                                value = rLogSlider,
                                onValueChange = { rLogSlider = it },
                                valueRange = -1.7f..-0.1f,
                                colors = SliderDefaults.colors(thumbColor = LabColors.Accel, activeTrackColor = LabColors.Accel)
                            )
                        }

                        OutlinedButton(
                            onClick = { resetAllFilters() },
                            modifier = Modifier.fillMaxWidth(),
                            shape = RoundedCornerShape(10.dp)
                        ) {
                            Text("Reset ES-EKF State & Covariance P", fontSize = 12.sp, color = LabColors.Accent)
                        }
                    }
                }

                Spacer(modifier = Modifier.height(14.dp))
            }
        }
    }
}
