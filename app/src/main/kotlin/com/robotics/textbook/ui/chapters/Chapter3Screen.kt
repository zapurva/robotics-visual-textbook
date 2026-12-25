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
import androidx.compose.material.icons.filled.Refresh
import androidx.compose.material3.Button
import androidx.compose.material3.ButtonDefaults
import androidx.compose.material3.ExperimentalMaterial3Api
import androidx.compose.material3.Icon
import androidx.compose.material3.IconButton
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.Scaffold
import androidx.compose.material3.Text
import androidx.compose.material3.TopAppBar
import androidx.compose.material3.TopAppBarDefaults
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.SideEffect
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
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
import com.robotics.textbook.gl.ScenePointCloud
import com.robotics.textbook.gl.SceneState
import com.robotics.textbook.gl.SceneVector
import com.robotics.textbook.gl.Viewport3D
import com.robotics.textbook.math.AllanAnalysisResult
import com.robotics.textbook.math.MagnetometerCalibrationResult
import com.robotics.textbook.math.Vec3
import com.robotics.textbook.sensors.BindSensorHubToLifecycle
import com.robotics.textbook.sensors.ImuSensorChannel
import com.robotics.textbook.sensors.ImuSensorHub
import com.robotics.textbook.ui.components.AllanPlot
import com.robotics.textbook.ui.components.LatexFormulaCard
import com.robotics.textbook.ui.components.SensorAvailabilityBanner
import com.robotics.textbook.ui.components.TextbookReaderView
import com.robotics.textbook.ui.theme.LabColors
import com.robotics.textbook.ui.theme.LabIcons
import kotlinx.coroutines.delay
import kotlin.math.PI
import java.util.Locale

private enum class Chapter3Tab(val label: String) {
    READ("Read"),
    MAG_ELLIPSOID("Mag Ellipsoid"),
    GYRO_BIAS("Gyro Bias"),
    ALLAN_DEV("Allan Dev")
}

private enum class MagCloudView(val label: String) {
    RAW("Raw"),
    CALIBRATED("Calibrated"),
    BOTH("Both")
}

private enum class AllanSensorChoice(val label: String, val unit: String) {
    GYRO("Gyroscope", "rad/s"),
    ACCEL("Accelerometer", "m/s²")
}

@OptIn(ExperimentalMaterial3Api::class)
@Composable
fun Chapter3Screen(
    onBack: () -> Unit,
    vm: Chapter3LabViewModel = viewModel()
) {
    val context = LocalContext.current
    val magRenderer = remember { GlSceneRenderer() }
    val gyroRenderer = remember { GlSceneRenderer() }

    var activeTab by rememberSaveable { mutableStateOf(Chapter3Tab.READ) }

    // --- Tab 2: Mag Ellipsoid State (backed by Chapter3LabViewModel) ---
    var magCapturing by remember { mutableStateOf(false) }
    var magCloudView by rememberSaveable { mutableStateOf(MagCloudView.RAW) }
    val magUi by vm.magUiFlow.collectAsState()

    // --- Tab 3: Gyro Bias State (backed by Chapter3LabViewModel) ---
    var gyroOverlay by rememberSaveable { mutableStateOf(false) }
    val gyroState by vm.gyroStateFlow.collectAsState()

    // --- Tab 4: Allan Deviation State (backed by Chapter3LabViewModel) ---
    var allanChoice by rememberSaveable { mutableStateOf(AllanSensorChoice.GYRO) }
    var allanRecording by remember { mutableStateOf(false) }
    val allanUi by vm.allanUiFlow.collectAsState()

    // Thread-safe volatile mirror of Compose control flags read from ImuSensorThread
    val sensorFlags = remember {
        object {
            @Volatile var activeTab: Chapter3Tab = Chapter3Tab.READ
            @Volatile var allanRecording: Boolean = false
            @Volatile var allanChoice: AllanSensorChoice = AllanSensorChoice.GYRO
            @Volatile var magCapturing: Boolean = false
        }
    }
    SideEffect {
        sensorFlags.activeTab = activeTab
        sensorFlags.allanRecording = allanRecording
        sensorFlags.allanChoice = allanChoice
        sensorFlags.magCapturing = magCapturing
    }

    // Single raw-uncalibrated high-rate sensor hub shared across Chapter 3 labs
    val sensorHub = remember {
        ImuSensorHub(
            context = context,
            samplingDelay = SensorManager.SENSOR_DELAY_FASTEST,
            useUncalibrated = true,
            enabledChannels = setOf(ImuSensorChannel.ACCEL, ImuSensorChannel.GYRO, ImuSensorChannel.MAG),
            recordHistory = false,
            onAccelSample = { tsNs, accel ->
                if (sensorFlags.activeTab == Chapter3Tab.ALLAN_DEV &&
                    sensorFlags.allanRecording &&
                    sensorFlags.allanChoice == AllanSensorChoice.ACCEL
                ) {
                    synchronized(vm.allanLock) {
                        if (vm.allanSamples.size < 60_000) {
                            if (vm.allanStartNs == 0L) vm.allanStartNs = tsNs
                            vm.allanLastNs = tsNs
                            vm.allanSamples.add(accel)
                        }
                    }
                }
            },
            onGyroSample = { tsNs, rawOmega ->
                val tab = sensorFlags.activeTab
                if (tab == Chapter3Tab.GYRO_BIAS) {
                    synchronized(vm.gyroLock) {
                        if (vm.gyroCollecting) {
                            if (vm.gyroCalStartNs == 0L) vm.gyroCalStartNs = tsNs
                            vm.gyroCalSum += rawOmega
                            vm.gyroCalCount++
                            if (tsNs - vm.gyroCalStartNs >= 3_000_000_000L && vm.gyroCalCount > 20) {
                                vm.gyroEstBias = vm.gyroCalSum / vm.gyroCalCount.toDouble()
                                vm.gyroCollecting = false
                                vm.gyroRawInt.reset()
                                vm.gyroCalInt.reset()
                                vm.gyroStartTsNs = tsNs
                            }
                        }
                        val prev = vm.gyroLastTsNs
                        vm.gyroLastTsNs = tsNs
                        if (vm.gyroStartTsNs == 0L) vm.gyroStartTsNs = tsNs
                        if (prev > 0L && tsNs > prev) {
                            val dt = ((tsNs - prev) * 1e-9).coerceIn(0.0, 0.05)
                            val rR = vm.gyroRawInt.step(rawOmega, dt)
                            val rC = vm.gyroCalInt.step(rawOmega - vm.gyroEstBias, dt)
                            if (tsNs - vm.gyroLastEmitNs >= 40_000_000L) {
                                vm.gyroLastEmitNs = tsNs
                                vm.gyroStateFlow.value = GyroBiasLabState(
                                    rRaw = rR,
                                    rCal = rC,
                                    rawDriftDeg = rR.log().norm() * 180.0 / PI,
                                    calDriftDeg = rC.log().norm() * 180.0 / PI,
                                    elapsedSec = (tsNs - vm.gyroStartTsNs) * 1e-9,
                                    estimatedBias = vm.gyroEstBias,
                                    calibrating = vm.gyroCollecting
                                )
                            }
                        }
                    }
                } else if (tab == Chapter3Tab.ALLAN_DEV &&
                    sensorFlags.allanRecording &&
                    sensorFlags.allanChoice == AllanSensorChoice.GYRO
                ) {
                    synchronized(vm.allanLock) {
                        if (vm.allanSamples.size < 60_000) {
                            if (vm.allanStartNs == 0L) vm.allanStartNs = tsNs
                            vm.allanLastNs = tsNs
                            vm.allanSamples.add(rawOmega)
                        }
                    }
                }
            },
            onMagSample = { tsNs, rawMag ->
                if (sensorFlags.activeTab == Chapter3Tab.MAG_ELLIPSOID) {
                    var snapshotCloud: List<Vec3>? = null
                    var snapshotOctants = 0
                    var shouldEmit = false
                    synchronized(vm.magLock) {
                        if (sensorFlags.magCapturing) {
                            // O(1) spatial downsampling + incremental 8-octant bitmask
                            vm.addMagSampleLocked(rawMag)
                        }
                        // Throttle snapshot copies & StateFlow emissions to ~15 Hz (eliminates O(N^2) churn)
                        if (tsNs - vm.magLastEmitNs >= 65_000_000L) {
                            vm.magLastEmitNs = tsNs
                            shouldEmit = true
                            if (vm.magCloudDirty) {
                                snapshotCloud = ArrayList(vm.magRawList)
                                snapshotOctants = Integer.bitCount(vm.magOctantMask)
                                vm.magCloudDirty = false
                            }
                        }
                    }
                    if (shouldEmit) {
                        val cloud = snapshotCloud
                        vm.magUiFlow.value = if (cloud != null) {
                            vm.magUiFlow.value.copy(
                                cloud = cloud,
                                octants = snapshotOctants,
                                latest = rawMag
                            )
                        } else {
                            vm.magUiFlow.value.copy(latest = rawMag)
                        }
                    }
                }
            }
        )
    }

    val sensorSnapshot by sensorHub.snapshot.collectAsState()
    val isLabTab = activeTab != Chapter3Tab.READ

    // Stream raw sensors only while in one of the interactive Lab tabs AND RESUMED
    BindSensorHubToLifecycle(
        sensorHub = sensorHub,
        enabled = isLabTab,
        onBeforeStart = {
            synchronized(vm.gyroLock) { vm.gyroLastTsNs = 0L }
            synchronized(vm.magLock) { vm.magLastEmitNs = 0L }
        }
    )

    // Automatically finalize Allan recording or cancel active gyro-bias calibration when switching tabs
    LaunchedEffect(activeTab) {
        if (activeTab != Chapter3Tab.ALLAN_DEV && allanRecording) {
            allanRecording = false
            sensorFlags.allanRecording = false
            vm.evaluateAllanAsync(minSamples = 30)
        }
        if (activeTab != Chapter3Tab.GYRO_BIAS) {
            synchronized(vm.gyroLock) {
                if (vm.gyroCollecting) {
                    vm.gyroCollecting = false
                    vm.gyroStateFlow.value = vm.gyroStateFlow.value.copy(calibrating = false)
                }
            }
        }
    }

    // Periodic off-main-thread Allan deviation computation while recording
    LaunchedEffect(allanRecording, activeTab) {
        while (allanRecording && activeTab == Chapter3Tab.ALLAN_DEV) {
            delay(1500)
            vm.evaluateAllanAsync(minSamples = 40)
        }
    }

    fun resetGyroBiasLab() {
        synchronized(vm.gyroLock) {
            vm.gyroRawInt.reset()
            vm.gyroCalInt.reset()
            vm.gyroLastTsNs = 0L
            vm.gyroStartTsNs = 0L
            vm.gyroStateFlow.value = GyroBiasLabState(
                estimatedBias = vm.gyroEstBias,
                androidBias = sensorHub.androidGyroBias
            )
        }
    }

    fun startGyroBiasCalibration() {
        synchronized(vm.gyroLock) {
            vm.gyroCalSum = Vec3.ZERO
            vm.gyroCalCount = 0
            vm.gyroCalStartNs = 0L
            vm.gyroCollecting = true
            vm.gyroStateFlow.value = vm.gyroStateFlow.value.copy(calibrating = true)
        }
    }

    fun clearMagCloud() {
        vm.clearMagCloud()
        magCloudView = MagCloudView.RAW
    }

    fun fitMagEllipsoid() {
        vm.fitMagEllipsoidAsync {
            magCloudView = MagCloudView.CALIBRATED
        }
    }

    fun clearAllan() {
        allanRecording = false
        sensorFlags.allanRecording = false
        vm.clearAllan()
    }

    Scaffold(
        containerColor = LabColors.Background,
        topBar = {
            TopAppBar(
                title = {
                    Column {
                        Text("Ch 3: Noise, Bias & Calibration", fontSize = 16.sp, fontWeight = FontWeight.SemiBold)
                        Text(
                            text = when (activeTab) {
                                Chapter3Tab.READ -> "Standalone Textbook • Tap derivations to expand"
                                Chapter3Tab.MAG_ELLIPSOID -> if (sensorHub.usingUncalibratedMag) "RAW Uncalibrated Mag • ${"%.0f".format(Locale.US, sensorSnapshot.magHz)} Hz" else "Magnetometer • ${"%.0f".format(Locale.US, sensorSnapshot.magHz)} Hz"
                                Chapter3Tab.GYRO_BIAS -> if (sensorHub.usingUncalibratedGyro) "RAW Uncalibrated Gyro • ${"%.0f".format(Locale.US, sensorSnapshot.gyroHz)} Hz" else "Gyroscope • ${"%.0f".format(Locale.US, sensorSnapshot.gyroHz)} Hz"
                                Chapter3Tab.ALLAN_DEV -> "Static Allan Lab • ${allanChoice.label}"
                            },
                            color = LabColors.TextSecondary,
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
                    if (activeTab == Chapter3Tab.MAG_ELLIPSOID) {
                        IconButton(onClick = { magRenderer.camera.reset() }) {
                            Icon(Icons.Default.Refresh, contentDescription = "Reset Camera")
                        }
                    } else if (activeTab == Chapter3Tab.GYRO_BIAS) {
                        IconButton(onClick = { resetGyroBiasLab() }) {
                            Icon(LabIcons.RestartAlt, contentDescription = "Zero Both")
                        }
                        IconButton(onClick = { gyroRenderer.camera.reset() }) {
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
            // Chapter 3 Tab Bar: Read | Mag Ellipsoid | Gyro Bias | Allan Dev
            Row(
                modifier = Modifier
                    .fillMaxWidth()
                    .background(LabColors.Surface)
                    .padding(horizontal = 10.dp, vertical = 8.dp)
                    .clip(RoundedCornerShape(10.dp))
                    .background(LabColors.Background)
                    .border(1.dp, LabColors.Border, RoundedCornerShape(10.dp))
                    .padding(3.dp),
                horizontalArrangement = Arrangement.spacedBy(3.dp)
            ) {
                Chapter3Tab.entries.forEach { tab ->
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
                            fontSize = 10.5.sp,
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
                    chapter = CHAPTER_3_TEXTBOOK,
                    onOpenLab = { key ->
                        when (key) {
                            "mag_ellipsoid" -> activeTab = Chapter3Tab.MAG_ELLIPSOID
                            "gyro_bias" -> {
                                resetGyroBiasLab()
                                activeTab = Chapter3Tab.GYRO_BIAS
                            }
                            "allan_dev" -> activeTab = Chapter3Tab.ALLAN_DEV
                        }
                    },
                    visible = activeTab == Chapter3Tab.READ,
                    modifier = Modifier.fillMaxSize()
                )

                when (activeTab) {
                    Chapter3Tab.READ -> Unit

                    Chapter3Tab.MAG_ELLIPSOID -> {
                        Column(modifier = Modifier.fillMaxSize()) {
                            if (!sensorHub.hasMag) {
                                SensorAvailabilityBanner(
                                    message = "No magnetometer detected on this device — ellipsoid calibration requires a 3-axis magnetometer.",
                                    modifier = Modifier.padding(horizontal = 14.dp, vertical = 6.dp)
                                )
                            } else if (!sensorHub.usingUncalibratedMag) {
                                SensorAvailabilityBanner(
                                    message = "Uncalibrated magnetometer stream unavailable — using OS-calibrated magnetometer (hard-iron offset may already be reduced).",
                                    modifier = Modifier.padding(horizontal = 14.dp, vertical = 6.dp)
                                )
                            }
                            MagEllipsoidLabView(
                                renderer = magRenderer,
                                rawSamples = magUi.cloud,
                                latestRaw = magUi.latest,
                                octants = magUi.octants,
                                capturing = magCapturing,
                                fitting = magUi.fitting,
                                cloudView = magCloudView,
                                calibration = magUi.calibration,
                                androidBias = sensorHub.androidMagBias,
                                onToggleCapture = {
                                    magCapturing = !magCapturing
                                    sensorFlags.magCapturing = magCapturing
                                },
                                onSelectView = { magCloudView = it },
                                onFit = { fitMagEllipsoid() },
                                onClear = { clearMagCloud() },
                                modifier = Modifier.weight(1f)
                            )
                        }
                    }

                    Chapter3Tab.GYRO_BIAS -> {
                        Column(modifier = Modifier.fillMaxSize()) {
                            if (sensorHub.hasGyro && !sensorHub.usingUncalibratedGyro) {
                                SensorAvailabilityBanner(
                                    message = "Uncalibrated gyroscope stream unavailable — using OS-calibrated gyroscope (residual drift will appear smaller).",
                                    modifier = Modifier.padding(horizontal = 14.dp, vertical = 6.dp)
                                )
                            }
                            GyroBiasLabView(
                                renderer = gyroRenderer,
                                state = gyroState.copy(androidBias = sensorHub.androidGyroBias),
                                overlay = gyroOverlay,
                                onToggleOverlay = { gyroOverlay = it },
                                onZeroBoth = { resetGyroBiasLab() },
                                onCalibrate3s = { startGyroBiasCalibration() },
                                modifier = Modifier.weight(1f)
                            )
                        }
                    }

                    Chapter3Tab.ALLAN_DEV -> {
                        AllanDevLabView(
                            choice = allanChoice,
                            recording = allanRecording,
                            sampleCount = allanUi.sampleCount,
                            analysis = allanUi.analysis,
                            onSelectChoice = { newChoice ->
                                clearAllan()
                                allanChoice = newChoice
                                sensorFlags.allanChoice = newChoice
                            },
                            onToggleRecord = {
                                if (allanRecording) {
                                    allanRecording = false
                                    sensorFlags.allanRecording = false
                                    // Trigger final off-main-thread evaluation on stop
                                    vm.evaluateAllanAsync(minSamples = 30)
                                } else {
                                    clearAllan()
                                    allanRecording = true
                                    sensorFlags.allanRecording = true
                                }
                            },
                            onClear = { clearAllan() },
                            modifier = Modifier.fillMaxSize()
                        )
                    }
                }
            }
        }
    }
}

@Composable
private fun MagEllipsoidLabView(
    renderer: GlSceneRenderer,
    rawSamples: List<Vec3>,
    latestRaw: Vec3,
    octants: Int,
    capturing: Boolean,
    fitting: Boolean,
    cloudView: MagCloudView,
    calibration: MagnetometerCalibrationResult?,
    androidBias: Vec3,
    onToggleCapture: () -> Unit,
    onSelectView: (MagCloudView) -> Unit,
    onFit: () -> Unit,
    onClear: () -> Unit,
    modifier: Modifier = Modifier
) {
    // Normalize 3D cloud cleanly to unit-sphere scale (~50 uT or fitted B0)
    val normScale = (calibration?.referenceFieldNorm ?: 50.0).coerceAtLeast(10.0)
    val rawPts3D = remember(rawSamples, normScale) { rawSamples.map { it / normScale } }
    val calPts3D = remember(rawSamples, calibration, normScale) {
        if (calibration == null) emptyList() else rawSamples.map { calibration.apply(it) / normScale }
    }

    val clouds = buildList {
        if (cloudView == MagCloudView.RAW || cloudView == MagCloudView.BOTH || calibration == null) {
            add(ScenePointCloud(rawPts3D, 0.75f, 0.52f, 0.99f, alpha = if (cloudView == MagCloudView.BOTH) 0.55f else 0.92f))
        }
        if (calibration != null && (cloudView == MagCloudView.CALIBRATED || cloudView == MagCloudView.BOTH)) {
            add(ScenePointCloud(calPts3D, 0.13f, 0.83f, 0.93f, alpha = 0.95f))
        }
    }

    val liveVec = if (calibration != null && cloudView == MagCloudView.CALIBRATED) {
        SceneVector(calibration.apply(latestRaw) / normScale, 0.13f, 0.83f, 0.93f, inBodyFrame = false)
    } else {
        SceneVector(latestRaw / normScale, 0.75f, 0.52f, 0.99f, inBodyFrame = false)
    }

    val sceneState = SceneState(
        showPrimaryBody = false,
        showGrid = true,
        showUnitSphere = true,
        showWorldAxes = true,
        vectors = listOf(liveVec),
        pointClouds = clouds
    )

    Column(
        modifier = modifier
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
            Viewport3D(sceneState = sceneState, renderer = renderer, modifier = Modifier.fillMaxSize())

            // Top-left Raw / Calibrated / Both switcher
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
                MagCloudView.entries.forEach { v ->
                    val enabled = v == MagCloudView.RAW || calibration != null
                    val selected = cloudView == v
                    Text(
                        text = v.label,
                        color = when {
                            selected -> LabColors.Background
                            enabled -> LabColors.TextSecondary
                            else -> LabColors.TextSecondary.copy(alpha = 0.35f)
                        },
                        fontSize = 11.sp,
                        fontWeight = FontWeight.SemiBold,
                        modifier = Modifier
                            .clip(RoundedCornerShape(7.dp))
                            .background(if (selected) LabColors.Accent else Color.Transparent)
                            .clickable(enabled = enabled) { onSelectView(v) }
                            .padding(horizontal = 9.dp, vertical = 4.dp)
                    )
                }
            }

            // Top-right 3D octant coverage badge
            Text(
                text = "3D Coverage: $octants/8",
                color = if (octants >= 7) LabColors.Success else LabColors.Accel,
                fontSize = 11.sp,
                fontFamily = FontFamily.Monospace,
                fontWeight = FontWeight.Bold,
                modifier = Modifier
                    .align(Alignment.TopEnd)
                    .padding(10.dp)
                    .background(LabColors.Surface.copy(alpha = 0.88f), RoundedCornerShape(8.dp))
                    .padding(horizontal = 8.dp, vertical = 4.dp)
            )

            // Bottom-left legend
            Row(
                modifier = Modifier
                    .align(Alignment.BottomStart)
                    .padding(10.dp)
                    .background(LabColors.Background.copy(alpha = 0.78f), RoundedCornerShape(8.dp))
                    .padding(horizontal = 8.dp, vertical = 4.dp),
                horizontalArrangement = Arrangement.spacedBy(10.dp)
            ) {
                Text("● Raw Cloud", color = LabColors.Mag, fontSize = 10.5.sp, fontWeight = FontWeight.Bold)
                if (calibration != null) {
                    Text("● Calibrated", color = LabColors.Gyro, fontSize = 10.5.sp, fontWeight = FontWeight.Bold)
                }
                Text("○ Unit Sphere (B₀)", color = LabColors.TextSecondary, fontSize = 10.5.sp)
            }
        }

        Column(
            modifier = Modifier
                .weight(1f)
                .verticalScroll(rememberScrollState()),
            verticalArrangement = Arrangement.spacedBy(10.dp)
        ) {
            LatexFormulaCard(
                latex = """\mathbf{B}_{\text{cal}} = A_{\text{soft}}\!\left(\tilde{\mathbf{B}}_{\text{raw}} - \mathbf{b}_{\text{hard}}\right), \quad A_{\text{soft}} = B_0(\tilde{Q}/\kappa)^{1/2}""",
                accentHex = "#C084FC"
            )

            // Capture & Calibration Controls
            Column(
                modifier = Modifier
                    .fillMaxWidth()
                    .background(LabColors.Surface, RoundedCornerShape(14.dp))
                    .border(1.dp, LabColors.Border, RoundedCornerShape(14.dp))
                    .padding(14.dp),
                verticalArrangement = Arrangement.spacedBy(10.dp)
            ) {
                Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                    Button(
                        onClick = onToggleCapture,
                        modifier = Modifier.weight(1f),
                        shape = RoundedCornerShape(10.dp),
                        colors = ButtonDefaults.buttonColors(
                            containerColor = if (capturing) LabColors.Danger else LabColors.Accent,
                            contentColor = LabColors.Background
                        )
                    ) {
                        Text(if (capturing) "Stop Capture" else "Start Figure-8", fontSize = 12.sp, fontWeight = FontWeight.Bold)
                    }
                    Button(
                        onClick = onFit,
                        enabled = rawSamples.size >= 12 && !fitting,
                        modifier = Modifier.weight(1f),
                        shape = RoundedCornerShape(10.dp),
                        colors = ButtonDefaults.buttonColors(
                            containerColor = LabColors.Mag,
                            contentColor = LabColors.Background
                        )
                    ) {
                        Text(if (fitting) "Fitting..." else "Fit Ellipsoid", fontSize = 12.sp, fontWeight = FontWeight.Bold)
                    }
                    OutlinedButton(
                        onClick = onClear,
                        shape = RoundedCornerShape(10.dp)
                    ) {
                        Text("Clear", fontSize = 12.sp, color = LabColors.TextSecondary)
                    }
                }

                Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.SpaceBetween) {
                    StatItem("Points", "${rawSamples.size}", LabColors.TextPrimary)
                    StatItem("Raw σ(‖B‖)", calibration?.let { "${"%.2f".format(Locale.US, it.rawNormStd)} μT" } ?: "—", LabColors.Mag)
                    StatItem("Cal σ(‖B‖)", calibration?.let { "${"%.2f".format(Locale.US, it.calNormStd)} μT" } ?: "—", LabColors.Success)
                    StatItem("B₀", calibration?.let { "${"%.1f".format(Locale.US, it.referenceFieldNorm)} μT" } ?: "—", LabColors.Gyro)
                }

                if (calibration != null) {
                    Column(
                        modifier = Modifier
                            .fillMaxWidth()
                            .background(LabColors.Background, RoundedCornerShape(10.dp))
                            .border(1.dp, LabColors.Border, RoundedCornerShape(10.dp))
                            .padding(10.dp),
                        verticalArrangement = Arrangement.spacedBy(4.dp)
                    ) {
                        Text(
                            text = if (calibration.isFullEllipsoid) "Fit: Full 9-Param Ellipsoid (Hard + Soft Iron)" else "Fit: 4-Param Sphere Fallback (wave in 3D for Soft Iron)",
                            color = if (calibration.isFullEllipsoid) LabColors.Success else LabColors.Accel,
                            fontSize = 11.5.sp,
                            fontWeight = FontWeight.SemiBold
                        )
                        Text(
                            text = "b_hard (ours) = (${"%+.1f".format(Locale.US, calibration.hardIronBias.x)}, ${"%+.1f".format(Locale.US, calibration.hardIronBias.y)}, ${"%+.1f".format(Locale.US, calibration.hardIronBias.z)}) μT",
                            color = LabColors.Gyro,
                            fontSize = 11.sp,
                            fontFamily = FontFamily.Monospace
                        )
                        Text(
                            text = "b_hard (OS)   = (${"%+.1f".format(Locale.US, androidBias.x)}, ${"%+.1f".format(Locale.US, androidBias.y)}, ${"%+.1f".format(Locale.US, androidBias.z)}) μT",
                            color = LabColors.TextSecondary,
                            fontSize = 11.sp,
                            fontFamily = FontFamily.Monospace
                        )
                        Text(
                            text = "Semi-axes = (${"%.1f".format(Locale.US, calibration.semiAxes.x)}, ${"%.1f".format(Locale.US, calibration.semiAxes.y)}, ${"%.1f".format(Locale.US, calibration.semiAxes.z)}) μT • ratio ${"%.2f".format(Locale.US, calibration.conditionRatio)}",
                            color = LabColors.TextSecondary,
                            fontSize = 11.sp,
                            fontFamily = FontFamily.Monospace
                        )
                    }
                } else {
                    Text(
                        text = "Tap Start Figure-8 and slowly rotate the phone around all 3 axes until 7/8 or 8/8 octants fill, then tap Fit Ellipsoid.",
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

@Composable
private fun GyroBiasLabView(
    renderer: GlSceneRenderer,
    state: GyroBiasLabState,
    overlay: Boolean,
    onToggleOverlay: (Boolean) -> Unit,
    onZeroBoth: () -> Unit,
    onCalibrate3s: () -> Unit,
    modifier: Modifier = Modifier
) {
    val leftOffset = if (overlay) Vec3.ZERO else Vec3(-0.78, 0.0, 0.0)
    val rightOffset = if (overlay) Vec3.ZERO else Vec3(0.78, 0.0, 0.0)
    val sceneState = SceneState(
        bodyRotation = state.rCal,
        showPrimaryBody = true,
        primaryOffset = leftOffset,
        secondaryBodies = listOf(
            SceneBody(
                rotation = state.rRaw,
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
        showWorldAxes = overlay
    )

    Column(
        modifier = modifier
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
            Viewport3D(sceneState = sceneState, renderer = renderer, modifier = Modifier.fillMaxSize())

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
                ModeChip("Side-by-Side", !overlay) { onToggleOverlay(false) }
                ModeChip("Overlay", overlay) { onToggleOverlay(true) }
            }

            Row(
                modifier = Modifier
                    .align(Alignment.BottomStart)
                    .padding(10.dp)
                    .background(LabColors.Background.copy(alpha = 0.78f), RoundedCornerShape(8.dp))
                    .padding(horizontal = 8.dp, vertical = 4.dp),
                horizontalArrangement = Arrangement.spacedBy(10.dp)
            ) {
                Text("■ Bias-Compensated", color = LabColors.Accent, fontSize = 10.5.sp, fontWeight = FontWeight.Bold)
                Text("■ Raw Uncalibrated", color = LabColors.Accel, fontSize = 10.5.sp, fontWeight = FontWeight.Bold)
            }
        }

        Column(
            modifier = Modifier
                .weight(1f)
                .verticalScroll(rememberScrollState()),
            verticalArrangement = Arrangement.spacedBy(10.dp)
        ) {
            LatexFormulaCard(
                latex = """\delta\theta(t) = b_g\,t + \int_0^t \eta_g(s)\,ds, \qquad \tilde{\boldsymbol{\omega}}_B - \hat{\mathbf{b}}_g \approx \boldsymbol{\omega}_B + \boldsymbol{\eta}_g""",
                accentHex = "#22D3EE"
            )

            Column(
                modifier = Modifier
                    .fillMaxWidth()
                    .background(LabColors.Surface, RoundedCornerShape(14.dp))
                    .border(1.dp, LabColors.Border, RoundedCornerShape(14.dp))
                    .padding(14.dp),
                verticalArrangement = Arrangement.spacedBy(10.dp)
            ) {
                Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.SpaceBetween) {
                    StatItem("Cal Drift", "${"%.2f".format(Locale.US, state.calDriftDeg)}°", LabColors.Success)
                    StatItem("Raw Drift", "${"%.2f".format(Locale.US, state.rawDriftDeg)}°", LabColors.Accel)
                    StatItem("Elapsed", "${"%.1f".format(Locale.US, state.elapsedSec)} s", LabColors.TextPrimary)
                }

                Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                    Button(
                        onClick = onCalibrate3s,
                        enabled = !state.calibrating,
                        modifier = Modifier.weight(1f),
                        shape = RoundedCornerShape(10.dp),
                        colors = ButtonDefaults.buttonColors(containerColor = LabColors.Accent, contentColor = LabColors.Background)
                    ) {
                        Text(if (state.calibrating) "Hold Flat (3s)..." else "Calibrate Bias (3s)", fontSize = 12.sp, fontWeight = FontWeight.Bold)
                    }
                    OutlinedButton(
                        onClick = onZeroBoth,
                        modifier = Modifier.weight(0.8f),
                        shape = RoundedCornerShape(10.dp)
                    ) {
                        Text("Zero Both", fontSize = 12.sp, color = LabColors.Accent)
                    }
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
                        text = "b_g (ours) = (${"%+.5f".format(Locale.US, state.estimatedBias.x)}, ${"%+.5f".format(Locale.US, state.estimatedBias.y)}, ${"%+.5f".format(Locale.US, state.estimatedBias.z)}) rad/s",
                        color = LabColors.Accent,
                        fontSize = 11.sp,
                        fontFamily = FontFamily.Monospace
                    )
                    Text(
                        text = "b_g (OS)   = (${"%+.5f".format(Locale.US, state.androidBias.x)}, ${"%+.5f".format(Locale.US, state.androidBias.y)}, ${"%+.5f".format(Locale.US, state.androidBias.z)}) rad/s",
                        color = LabColors.TextSecondary,
                        fontSize = 11.sp,
                        fontFamily = FontFamily.Monospace
                    )
                    Text(
                        text = "Set the phone flat on a desk, tap Calibrate Bias (3s), and watch the raw uncalibrated rig drift linearly O(t) while the compensated rig holds steady.",
                        color = LabColors.TextSecondary,
                        fontSize = 11.sp,
                        lineHeight = 15.sp
                    )
                }
            }
            Spacer(modifier = Modifier.height(14.dp))
        }
    }
}

@Composable
private fun AllanDevLabView(
    choice: AllanSensorChoice,
    recording: Boolean,
    sampleCount: Int,
    analysis: AllanAnalysisResult?,
    onSelectChoice: (AllanSensorChoice) -> Unit,
    onToggleRecord: () -> Unit,
    onClear: () -> Unit,
    modifier: Modifier = Modifier
) {
    Column(
        modifier = modifier
            .verticalScroll(rememberScrollState())
            .padding(horizontal = 14.dp, vertical = 10.dp),
        verticalArrangement = Arrangement.spacedBy(10.dp)
    ) {
        // Sensor Toggle: Gyroscope | Accelerometer
        Row(
            modifier = Modifier
                .fillMaxWidth()
                .clip(RoundedCornerShape(10.dp))
                .background(LabColors.Surface)
                .border(1.dp, LabColors.Border, RoundedCornerShape(10.dp))
                .padding(4.dp),
            horizontalArrangement = Arrangement.spacedBy(4.dp)
        ) {
            AllanSensorChoice.entries.forEach { c ->
                val selected = choice == c
                Box(
                    modifier = Modifier
                        .weight(1f)
                        .clip(RoundedCornerShape(7.dp))
                        .background(if (selected) LabColors.Accent else Color.Transparent)
                        .clickable { onSelectChoice(c) }
                        .padding(vertical = 7.dp),
                    contentAlignment = Alignment.Center
                ) {
                    Text(
                        text = "${c.label} (${c.unit})",
                        color = if (selected) LabColors.Background else LabColors.TextSecondary,
                        fontSize = 12.sp,
                        fontWeight = FontWeight.SemiBold
                    )
                }
            }
        }

        // Log-Log Allan Deviation Plot
        AllanPlot(analysis = analysis, unitLabel = choice.unit)

        LatexFormulaCard(
            latex = """\sigma_A(\tau) = \frac{N}{\sqrt{\tau}} \;\;\text{(slope } -\tfrac{1}{2}\text{)}, \qquad B \approx \frac{\min_\tau \sigma_A(\tau)}{0.664}""",
            accentHex = "#FBBF24"
        )

        // Controls & Extracted Stochastic Parameters Card
        Column(
            modifier = Modifier
                .fillMaxWidth()
                .background(LabColors.Surface, RoundedCornerShape(14.dp))
                .border(1.dp, LabColors.Border, RoundedCornerShape(14.dp))
                .padding(14.dp),
            verticalArrangement = Arrangement.spacedBy(10.dp)
        ) {
            Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                Button(
                    onClick = onToggleRecord,
                    modifier = Modifier.weight(1f),
                    shape = RoundedCornerShape(10.dp),
                    colors = ButtonDefaults.buttonColors(
                        containerColor = if (recording) LabColors.Danger else LabColors.Accent,
                        contentColor = LabColors.Background
                    )
                ) {
                    Text(if (recording) "Stop Static Capture" else "Start Static Capture", fontSize = 12.sp, fontWeight = FontWeight.Bold)
                }
                OutlinedButton(onClick = onClear, shape = RoundedCornerShape(10.dp)) {
                    Text("Clear", fontSize = 12.sp, color = LabColors.TextSecondary)
                }
            }

            Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.SpaceBetween) {
                StatItem("Samples", "$sampleCount", LabColors.TextPrimary)
                StatItem("Duration", analysis?.let { "${"%.1f".format(Locale.US, it.durationSec)} s" } ?: "0.0 s", LabColors.Accent)
                StatItem("Rate", analysis?.let { "${"%.0f".format(Locale.US, it.sampleRateHz)} Hz" } ?: "—", LabColors.TextSecondary)
            }

            if (analysis != null) {
                val meanN = (analysis.whiteNoiseDensity.x + analysis.whiteNoiseDensity.y + analysis.whiteNoiseDensity.z) / 3.0
                val meanB = (analysis.biasInstability.x + analysis.biasInstability.y + analysis.biasInstability.z) / 3.0

                Column(
                    modifier = Modifier
                        .fillMaxWidth()
                        .background(LabColors.Background, RoundedCornerShape(10.dp))
                        .border(1.dp, LabColors.Border, RoundedCornerShape(10.dp))
                        .padding(10.dp),
                    verticalArrangement = Arrangement.spacedBy(4.dp)
                ) {
                    if (choice == AllanSensorChoice.GYRO) {
                        // Convert rad/sqrt(s) -> deg/sqrt(hr) via (180/pi) * 60
                        val arwDegPerSqrtHr = meanN * (180.0 / PI) * 60.0
                        // Convert rad/s -> deg/hr via (180/pi) * 3600
                        val biasDegPerHr = meanB * (180.0 / PI) * 3600.0
                        Text(
                            text = "Angle Random Walk N ≈ ${"%.2e".format(Locale.US, meanN)} rad/√s (${"%.3f".format(Locale.US, arwDegPerSqrtHr)} °/√hr)",
                            color = LabColors.Accel,
                            fontSize = 11.5.sp,
                            fontFamily = FontFamily.Monospace
                        )
                        Text(
                            text = "Bias Instability B  ≤ ${"%.2e".format(Locale.US, meanB)} rad/s (${"%.1f".format(Locale.US, biasDegPerHr)} °/hr)",
                            color = LabColors.Success,
                            fontSize = 11.5.sp,
                            fontFamily = FontFamily.Monospace
                        )
                    } else {
                        Text(
                            text = "Velocity Random Walk N ≈ ${"%.2e".format(Locale.US, meanN)} (m/s²)/√Hz",
                            color = LabColors.Accel,
                            fontSize = 11.5.sp,
                            fontFamily = FontFamily.Monospace
                        )
                        Text(
                            text = "Accel Bias Instab. B   ≤ ${"%.2e".format(Locale.US, meanB)} m/s²",
                            color = LabColors.Success,
                            fontSize = 11.5.sp,
                            fontFamily = FontFamily.Monospace
                        )
                    }
                    Text(
                        text = "Static Mean = (${"%+.4f".format(Locale.US, analysis.meanBias.x)}, ${"%+.4f".format(Locale.US, analysis.meanBias.y)}, ${"%+.4f".format(Locale.US, analysis.meanBias.z)}) ${choice.unit}",
                        color = LabColors.TextSecondary,
                        fontSize = 11.sp,
                        fontFamily = FontFamily.Monospace
                    )
                }
            } else {
                Text(
                    text = "Leave the phone untouched on a rigid surface for 15–30 seconds. The Allan curve updates live every 1.5 s as cluster times τ expand.",
                    color = LabColors.TextSecondary,
                    fontSize = 11.5.sp,
                    lineHeight = 16.sp
                )
            }
        }
        Spacer(modifier = Modifier.height(14.dp))
    }
}

@Composable
private fun ModeChip(label: String, selected: Boolean, onClick: () -> Unit) {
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
private fun StatItem(label: String, value: String, color: Color) {
    Column(horizontalAlignment = Alignment.CenterHorizontally) {
        Text(label, color = LabColors.TextSecondary, fontSize = 10.sp)
        Text(
            text = value,
            color = color,
            fontSize = 13.sp,
            fontFamily = FontFamily.Monospace,
            fontWeight = FontWeight.Bold
        )
    }
}
