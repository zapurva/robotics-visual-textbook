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
import androidx.compose.runtime.mutableDoubleStateOf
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
import com.robotics.textbook.gl.Viewport3D
import com.robotics.textbook.math.StaticAttitudeSolver
import com.robotics.textbook.math.TriadPriority
import com.robotics.textbook.math.Vec3
import com.robotics.textbook.sensors.BindSensorHubToLifecycle
import com.robotics.textbook.sensors.ImuSensorChannel
import com.robotics.textbook.sensors.ImuSensorHub
import com.robotics.textbook.ui.components.LatexFormulaCard
import com.robotics.textbook.ui.components.SensorAvailabilityBanner
import com.robotics.textbook.ui.components.TextbookReaderView
import com.robotics.textbook.ui.theme.LabColors
import com.robotics.textbook.ui.theme.LabIcons
import kotlin.math.PI
import java.util.Locale

private enum class Chapter4Tab(val label: String) {
    READ("Read"),
    TRIAD_VS_SVD("TRIAD vs SVD"),
    STATIC_VS_GYRO("Static vs Gyro")
}

@OptIn(ExperimentalMaterial3Api::class)
@Composable
fun Chapter4Screen(
    onBack: () -> Unit,
    vm: Chapter4LabViewModel = viewModel()
) {
    val context = LocalContext.current
    val renderer = remember { GlSceneRenderer() }

    var activeTab by rememberSaveable { mutableStateOf(Chapter4Tab.READ) }
    var overlay by rememberSaveable { mutableStateOf(false) }
    var paused by remember { mutableStateOf(false) }

    // TRIAD vs Wahba controls
    var triadPriority by rememberSaveable { mutableStateOf(TriadPriority.GRAVITY_PRIMARY) }
    var accelWeightFrac by rememberSaveable { mutableFloatStateOf(0.50f) } // 0.01 .. 0.99
    var refDipRad by rememberSaveable { mutableDoubleStateOf(30.0 * PI / 180.0) }
    var dipAutoInitialized by rememberSaveable { mutableStateOf(false) }

    // High-rate pure gyro integrator for Tab 3 (backed by Chapter4LabViewModel)
    val gyroRot by vm.gyroRotFlow.collectAsState()

    val sensorHub = remember {
        ImuSensorHub(
            context = context,
            samplingDelay = SensorManager.SENSOR_DELAY_FASTEST,
            enabledChannels = setOf(ImuSensorChannel.ACCEL, ImuSensorChannel.GYRO, ImuSensorChannel.MAG),
            recordHistory = false,
            onGyroSample = { tsNs, omega ->
                synchronized(vm.gyroLock) {
                    val prev = vm.lastTsNs
                    vm.lastTsNs = tsNs
                    if (prev > 0L && tsNs > prev) {
                        val dt = ((tsNs - prev) * 1e-9).coerceIn(0.0, 0.05)
                        val r = vm.gyroIntegrator.step(omega, dt)
                        if (tsNs - vm.lastEmitNs >= 40_000_000L) {
                            vm.lastEmitNs = tsNs
                            vm.gyroRotFlow.value = r
                        }
                    }
                }
            }
        )
    }

    val snapshot by sensorHub.snapshot.collectAsState()
    val isLabTab = activeTab != Chapter4Tab.READ

    BindSensorHubToLifecycle(
        sensorHub = sensorHub,
        enabled = isLabTab,
        onBeforeStart = {
            synchronized(vm.gyroLock) { vm.lastTsNs = 0L }
        }
    )

    // Auto-initialize local dip angle off-composition once genuine accel + mag readings arrive
    LaunchedEffect(isLabTab, dipAutoInitialized, snapshot.hasReceivedAccel, snapshot.hasReceivedMag, snapshot.accel, snapshot.mag) {
        if (isLabTab && !dipAutoInitialized &&
            snapshot.hasReceivedAccel && snapshot.hasReceivedMag &&
            snapshot.accel.norm() > 5.0 && snapshot.mag.norm() > 10.0
        ) {
            refDipRad = StaticAttitudeSolver.estimateDipAngleRad(snapshot.accel, snapshot.mag)
            dipAutoInitialized = true
        }
    }

    val wA = accelWeightFrac.toDouble()
    val wM = (1.0 - wA).coerceAtLeast(0.01)

    val wahbaEst = remember(snapshot.accel, snapshot.mag, refDipRad, wA, wM) {
        StaticAttitudeSolver.solveWahbaSvd(
            accelBody = snapshot.accel,
            magBody = snapshot.mag,
            dipAngleRad = refDipRad,
            weightAccel = wA,
            weightMag = wM
        )
    }

    val triadEst = remember(activeTab, snapshot.accel, snapshot.mag, refDipRad, triadPriority, wA, wM) {
        if (activeTab == Chapter4Tab.TRIAD_VS_SVD) {
            StaticAttitudeSolver.solveTriad(
                accelBody = snapshot.accel,
                magBody = snapshot.mag,
                dipAngleRad = refDipRad,
                priority = triadPriority,
                weightAccelForLoss = wA,
                weightMagForLoss = wM
            )
        } else {
            null
        }
    }

    // Initialize pure gyro orientation to static attitude on first entry into Static vs Gyro tab
    LaunchedEffect(activeTab, wahbaEst, snapshot.accel) {
        if (activeTab == Chapter4Tab.STATIC_VS_GYRO && !vm.syncedToStatic && !wahbaEst.collinearWarning && snapshot.accel.norm() > 5.0) {
            synchronized(vm.gyroLock) {
                vm.gyroIntegrator.reset(wahbaEst.rotation)
                vm.gyroRotFlow.value = wahbaEst.rotation
                vm.syncedToStatic = true
            }
        }
    }

    fun syncGyroToStatic() {
        synchronized(vm.gyroLock) {
            vm.gyroIntegrator.reset(wahbaEst.rotation)
            vm.gyroRotFlow.value = wahbaEst.rotation
            vm.lastTsNs = 0L
            vm.syncedToStatic = true
        }
    }

    val leftOffset = if (overlay) Vec3.ZERO else Vec3(-0.78, 0.0, 0.0)
    val rightOffset = if (overlay) Vec3.ZERO else Vec3(0.78, 0.0, 0.0)

    val sceneState = when (activeTab) {
        Chapter4Tab.TRIAD_VS_SVD -> SceneState(
            bodyRotation = wahbaEst.rotation,
            showPrimaryBody = true,
            primaryOffset = leftOffset,
            secondaryBodies = listOf(
                SceneBody(
                    rotation = (triadEst ?: wahbaEst).rotation,
                    offset = rightOffset,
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

        Chapter4Tab.STATIC_VS_GYRO -> SceneState(
            bodyRotation = gyroRot,
            showPrimaryBody = true,
            primaryOffset = leftOffset,
            secondaryBodies = listOf(
                SceneBody(
                    rotation = wahbaEst.rotation,
                    offset = rightOffset,
                    wireframeR = 0.06f,
                    wireframeG = 0.73f,
                    wireframeB = 0.51f,
                    wireframeOnly = overlay,
                    drawAxes = true
                )
            ),
            showGrid = true,
            showUnitSphere = false,
            showWorldAxes = true
        )

        Chapter4Tab.READ -> SceneState()
    }

    val dipResDeg = StaticAttitudeSolver.radToDeg(wahbaEst.dipResidualRad)
    val measDipDeg = StaticAttitudeSolver.radToDeg(wahbaEst.measuredDipRad)
    val refDipDeg = StaticAttitudeSolver.radToDeg(refDipRad)
    val accelShock = wahbaEst.accelDisturbanceMs2

    Scaffold(
        containerColor = LabColors.Background,
        topBar = {
            TopAppBar(
                title = {
                    Column {
                        Text("Ch 4: Static Attitude (Wahba)", fontSize = 16.sp, fontWeight = FontWeight.SemiBold)
                        Text(
                            text = when {
                                !isLabTab -> "Standalone Textbook • Tap derivations to expand"
                                paused -> "PAUSED — Drag to inspect 3D"
                                else -> "LIVE • Accel ${"%.0f".format(Locale.US, snapshot.accelHz)} Hz • Mag ${"%.0f".format(Locale.US, snapshot.magHz)} Hz"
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
                            if (!paused) synchronized(vm.gyroLock) { vm.lastTsNs = 0L }
                        }) {
                            Icon(
                                if (paused) Icons.Default.PlayArrow else LabIcons.Pause,
                                contentDescription = if (paused) "Resume" else "Pause",
                                tint = if (paused) LabColors.Accel else LabColors.TextPrimary
                            )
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
            // Chapter 4 Tab Bar: Read | TRIAD vs SVD | Static vs Gyro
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
                Chapter4Tab.entries.forEach { tab ->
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
                            fontSize = 11.5.sp,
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
                    chapter = CHAPTER_4_TEXTBOOK,
                    onOpenLab = { key ->
                        when (key) {
                            "triad_svd" -> activeTab = Chapter4Tab.TRIAD_VS_SVD
                            "static_vs_gyro" -> {
                                vm.syncedToStatic = false
                                activeTab = Chapter4Tab.STATIC_VS_GYRO
                            }
                        }
                    },
                    visible = activeTab == Chapter4Tab.READ,
                    modifier = Modifier.fillMaxSize()
                )

                if (activeTab != Chapter4Tab.READ) {
                    Column(
                        modifier = Modifier
                            .fillMaxSize()
                            .padding(horizontal = 14.dp, vertical = 10.dp),
                        verticalArrangement = Arrangement.spacedBy(10.dp)
                    ) {
                        if (!sensorHub.hasMag) {
                            SensorAvailabilityBanner(
                                message = "No magnetometer detected on this device — TRIAD/Wahba require two non-collinear vector sensors."
                            )
                        }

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

                            // Top-left Side-by-Side / Overlay toggle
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
                                ToggleChip("Side-by-Side", !overlay) { overlay = false }
                                ToggleChip("Overlay", overlay) { overlay = true }
                            }

                            // Top-right Disturbance Alert Pill
                            val disturbanceAlert = when {
                                wahbaEst.collinearWarning -> "COLLINEAR VECTORS"
                                accelShock > 1.8 -> "ACCEL SHOCK ${"%.1f".format(Locale.US, accelShock)} m/s²"
                                dipResDeg > 8.0 -> "MAG DISTURB ΔI = ${"%.1f".format(Locale.US, dipResDeg)}°"
                                else -> null
                            }
                            if (disturbanceAlert != null) {
                                Text(
                                    text = disturbanceAlert,
                                    color = LabColors.TextPrimary,
                                    fontSize = 10.5.sp,
                                    fontWeight = FontWeight.Bold,
                                    fontFamily = FontFamily.Monospace,
                                    modifier = Modifier
                                        .align(Alignment.TopEnd)
                                        .padding(10.dp)
                                        .background(LabColors.Danger.copy(alpha = 0.9f), RoundedCornerShape(8.dp))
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
                                if (activeTab == Chapter4Tab.TRIAD_VS_SVD) {
                                    Text("■ Wahba SVD", color = LabColors.Accent, fontSize = 10.5.sp, fontWeight = FontWeight.Bold)
                                    Text(
                                        text = if (triadPriority == TriadPriority.GRAVITY_PRIMARY) "■ TRIAD (Grav-1st)" else "■ TRIAD (Mag-1st)",
                                        color = LabColors.Accel,
                                        fontSize = 10.5.sp,
                                        fontWeight = FontWeight.Bold
                                    )
                                } else {
                                    Text("■ Pure SO(3) Gyro", color = LabColors.Accent, fontSize = 10.5.sp, fontWeight = FontWeight.Bold)
                                    Text("■ Static Wahba", color = LabColors.Success, fontSize = 10.5.sp, fontWeight = FontWeight.Bold)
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
                            // Single reused LatexFormulaCard across Lab tabs (avoids WebView teardown/recreation)
                            val (activeFormula, activeAccent) = if (activeTab == Chapter4Tab.TRIAD_VS_SVD) {
                                """B = w_a \hat{\mathbf{r}}_a \hat{\mathbf{b}}_a^\top + w_m \hat{\mathbf{r}}_m \hat{\mathbf{b}}_m^\top = U\Sigma V^\top, \quad R^* = U\,\mathrm{diag}(1,1,\det U\det V)\,V^\top""" to "#38BDF8"
                            } else {
                                """R_{\text{static}} = \arg\min_{R\in SO(3)} L(R) \quad\text{vs.}\quad R_{\text{gyro},k+1} = R_{\text{gyro},k}\,\mathrm{Exp}(\boldsymbol{\omega}_k \Delta t)""" to "#10B981"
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
                                if (activeTab == Chapter4Tab.TRIAD_VS_SVD) {
                                    val activeTriad = triadEst ?: wahbaEst
                                    val splitDeg = StaticAttitudeSolver.radToDeg((activeTriad.rotation boxminus wahbaEst.rotation).norm())

                                    Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.SpaceBetween) {
                                        MetricCell("Split Angle", "${"%.2f".format(Locale.US, splitDeg)}°", if (splitDeg > 5.0) LabColors.Accel else LabColors.Success)
                                        MetricCell("Dip I (meas)", "${"%+.1f".format(Locale.US, measDipDeg)}°", LabColors.Gyro)
                                        MetricCell("Dip ΔI", "${"%.1f".format(Locale.US, dipResDeg)}°", if (dipResDeg > 8.0) LabColors.Danger else LabColors.TextPrimary)
                                    }

                                    // TRIAD Priority Selector
                                    Column(verticalArrangement = Arrangement.spacedBy(6.dp)) {
                                        Text("TRIAD Primary Anchor Vector", color = LabColors.TextSecondary, fontSize = 11.5.sp)
                                        Row(
                                            modifier = Modifier.fillMaxWidth(),
                                            horizontalArrangement = Arrangement.spacedBy(6.dp)
                                        ) {
                                            PriorityPill(
                                                label = "Gravity Primary",
                                                selected = triadPriority == TriadPriority.GRAVITY_PRIMARY,
                                                color = LabColors.Accel,
                                                modifier = Modifier.weight(1f)
                                            ) { triadPriority = TriadPriority.GRAVITY_PRIMARY }
                                            PriorityPill(
                                                label = "Mag Primary",
                                                selected = triadPriority == TriadPriority.MAG_PRIMARY,
                                                color = LabColors.Mag,
                                                modifier = Modifier.weight(1f)
                                            ) { triadPriority = TriadPriority.MAG_PRIMARY }
                                        }
                                    }

                                    // Wahba SVD Weight Slider
                                    Column(verticalArrangement = Arrangement.spacedBy(2.dp)) {
                                        Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.SpaceBetween) {
                                            Text("Wahba Weights", color = LabColors.TextSecondary, fontSize = 11.5.sp)
                                            Text(
                                                text = "w_a = ${(accelWeightFrac * 100).toInt()}%  •  w_m = ${100 - (accelWeightFrac * 100).toInt()}%",
                                                color = LabColors.Accent,
                                                fontSize = 11.5.sp,
                                                fontFamily = FontFamily.Monospace,
                                                fontWeight = FontWeight.Bold
                                            )
                                        }
                                        Slider(
                                            value = accelWeightFrac,
                                            onValueChange = { accelWeightFrac = it },
                                            valueRange = 0.01f..0.99f,
                                            colors = SliderDefaults.colors(
                                                thumbColor = LabColors.Accent,
                                                activeTrackColor = LabColors.Accent,
                                                inactiveTrackColor = LabColors.Border
                                            )
                                        )
                                    }

                                    // Wahba Loss & Reference Dip Box
                                    Column(
                                        modifier = Modifier
                                            .fillMaxWidth()
                                            .background(LabColors.Background, RoundedCornerShape(10.dp))
                                            .border(1.dp, LabColors.Border, RoundedCornerShape(10.dp))
                                            .padding(10.dp),
                                        verticalArrangement = Arrangement.spacedBy(4.dp)
                                    ) {
                                        Text(
                                            text = "L(R_SVD)   = ${"%.5f".format(Locale.US, wahbaEst.wahbaLoss)}  (global min on SO(3))",
                                            color = LabColors.Accent,
                                            fontSize = 11.sp,
                                            fontFamily = FontFamily.Monospace
                                        )
                                        Text(
                                            text = "L(R_TRIAD) = ${"%.5f".format(Locale.US, activeTriad.wahbaLoss)}",
                                            color = LabColors.Accel,
                                            fontSize = 11.sp,
                                            fontFamily = FontFamily.Monospace
                                        )
                                        Text(
                                            text = "Reference Dip I_ref = ${"%+.1f".format(Locale.US, refDipDeg)}° • |‖f‖ − g| = ${"%.2f".format(Locale.US, accelShock)} m/s²",
                                            color = LabColors.TextSecondary,
                                            fontSize = 11.sp,
                                            fontFamily = FontFamily.Monospace
                                        )
                                    }

                                    Button(
                                        onClick = {
                                            refDipRad = StaticAttitudeSolver.estimateDipAngleRad(snapshot.accel, snapshot.mag)
                                            dipAutoInitialized = true
                                        },
                                        modifier = Modifier.fillMaxWidth(),
                                        shape = RoundedCornerShape(10.dp),
                                        colors = ButtonDefaults.buttonColors(containerColor = LabColors.Accent, contentColor = LabColors.Background)
                                    ) {
                                        Text("Capture Local Dip Angle I_ref (Hold Still Away From Metal)", fontSize = 12.sp, fontWeight = FontWeight.Bold)
                                    }
                                } else {
                                    // Tab 3: Static vs Gyro
                                    val splitDeg = StaticAttitudeSolver.radToDeg((wahbaEst.rotation boxminus gyroRot).norm())

                                    Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.SpaceBetween) {
                                        MetricCell("Split Angle", "${"%.1f".format(Locale.US, splitDeg)}°", if (splitDeg > 8.0) LabColors.Accel else LabColors.Success)
                                        MetricCell("|‖f‖ − g|", "${"%.2f".format(Locale.US, accelShock)} m/s²", if (accelShock > 1.8) LabColors.Danger else LabColors.TextPrimary)
                                        MetricCell("Dip ΔI", "${"%.1f".format(Locale.US, dipResDeg)}°", if (dipResDeg > 8.0) LabColors.Danger else LabColors.TextPrimary)
                                    }

                                    Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                                        Button(
                                            onClick = { syncGyroToStatic() },
                                            modifier = Modifier.weight(1f),
                                            shape = RoundedCornerShape(10.dp),
                                            colors = ButtonDefaults.buttonColors(containerColor = LabColors.Accent, contentColor = LabColors.Background)
                                        ) {
                                            Text("Sync Gyro to Static", fontSize = 12.sp, fontWeight = FontWeight.Bold)
                                        }
                                        OutlinedButton(
                                            onClick = {
                                                refDipRad = StaticAttitudeSolver.estimateDipAngleRad(snapshot.accel, snapshot.mag)
                                                dipAutoInitialized = true
                                            },
                                            shape = RoundedCornerShape(10.dp)
                                        ) {
                                            Text("Capture I_ref", fontSize = 12.sp, color = LabColors.TextSecondary)
                                        }
                                    }

                                    Text(
                                        text = "Tap Sync Gyro to Static, then shake the phone briskly or bring it near a laptop: Static Wahba jumps immediately with linear acceleration or magnetic distortion, while Pure Gyro stays smooth—motivating Chapter 5's sensor fusion!",
                                        color = LabColors.TextSecondary,
                                        fontSize = 11.5.sp,
                                        lineHeight = 16.sp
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
private fun ToggleChip(label: String, selected: Boolean, onClick: () -> Unit) {
    Text(
        text = label,
        color = if (selected) LabColors.Background else LabColors.TextSecondary,
        fontSize = 11.sp,
        fontWeight = FontWeight.SemiBold,
        modifier = Modifier
            .clip(RoundedCornerShape(7.dp))
            .background(if (selected) LabColors.Accent else Color.Transparent)
            .clickable(onClick = onClick)
            .padding(horizontal = 9.dp, vertical = 4.dp)
    )
}

@Composable
private fun PriorityPill(
    label: String,
    selected: Boolean,
    color: Color,
    modifier: Modifier,
    onClick: () -> Unit
) {
    Box(
        modifier = modifier
            .clip(RoundedCornerShape(8.dp))
            .background(if (selected) color.copy(alpha = 0.18f) else LabColors.Background)
            .border(1.dp, if (selected) color.copy(alpha = 0.75f) else LabColors.Border, RoundedCornerShape(8.dp))
            .clickable(onClick = onClick)
            .padding(vertical = 8.dp),
        contentAlignment = Alignment.Center
    ) {
        Text(
            text = label,
            color = if (selected) color else LabColors.TextSecondary,
            fontSize = 12.sp,
            fontWeight = FontWeight.SemiBold
        )
    }
}

@Composable
private fun MetricCell(label: String, value: String, color: Color) {
    Column(horizontalAlignment = Alignment.CenterHorizontally) {
        Text(label, color = LabColors.TextSecondary, fontSize = 10.sp)
        Text(
            text = value,
            color = color,
            fontSize = 13.5.sp,
            fontFamily = FontFamily.Monospace,
            fontWeight = FontWeight.Bold
        )
    }
}
