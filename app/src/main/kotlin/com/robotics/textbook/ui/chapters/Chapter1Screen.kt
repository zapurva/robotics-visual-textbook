package com.robotics.textbook.ui.chapters

import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.clickable
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.ExperimentalLayoutApi
import androidx.compose.foundation.layout.FlowRow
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
import androidx.compose.material3.ExperimentalMaterial3Api
import androidx.compose.material3.FilterChip
import androidx.compose.material3.FilterChipDefaults
import androidx.compose.material3.Icon
import androidx.compose.material3.IconButton
import androidx.compose.material3.Scaffold
import androidx.compose.material3.Text
import androidx.compose.material3.TopAppBar
import androidx.compose.material3.TopAppBarDefaults
import androidx.compose.runtime.Composable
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
import com.robotics.textbook.gl.GlSceneRenderer
import com.robotics.textbook.gl.SceneState
import com.robotics.textbook.gl.SceneVector
import com.robotics.textbook.gl.Viewport3D
import com.robotics.textbook.math.SO3
import com.robotics.textbook.math.Vec3
import com.robotics.textbook.sensors.BindSensorHubToLifecycle
import com.robotics.textbook.sensors.ImuSensorHub
import com.robotics.textbook.ui.components.LatexFormulaCard
import com.robotics.textbook.ui.components.SensorAvailabilityBanner
import com.robotics.textbook.ui.components.SignalPlot
import com.robotics.textbook.ui.components.TextbookReaderView
import com.robotics.textbook.ui.theme.LabColors
import com.robotics.textbook.ui.theme.LabIcons
import java.util.Locale

private enum class Chapter1Tab(val label: String) {
    READ("Read"),
    LAB("3D Sensor Lab")
}

private enum class FrameMode { BODY, WORLD }
private enum class PlotChannel { ACCEL, GYRO, MAG }

@OptIn(ExperimentalMaterial3Api::class, ExperimentalLayoutApi::class)
@Composable
fun Chapter1Screen(onBack: () -> Unit) {
    val context = LocalContext.current
    val sensorHub = remember {
        ImuSensorHub(
            context = context,
            recordHistory = true,
            emitIntervalNs = ImuSensorHub.PLOT_EMIT_INTERVAL_NS
        )
    }
    val renderer = remember { GlSceneRenderer() }

    val snapshot by sensorHub.snapshot.collectAsState()

    var activeTab by rememberSaveable { mutableStateOf(Chapter1Tab.READ) }
    var paused by remember { mutableStateOf(false) }
    var frameMode by rememberSaveable { mutableStateOf(FrameMode.BODY) }
    var showAccel by rememberSaveable { mutableStateOf(true) }
    var showGyro by rememberSaveable { mutableStateOf(true) }
    var showMag by rememberSaveable { mutableStateOf(true) }
    var showSphere by rememberSaveable { mutableStateOf(true) }
    var selectedPlot by rememberSaveable { mutableStateOf(PlotChannel.ACCEL) }

    // Stream sensors only while in the interactive 3D Lab tab AND lifecycle is RESUMED
    BindSensorHubToLifecycle(
        sensorHub = sensorHub,
        enabled = activeTab == Chapter1Tab.LAB
    )

    val vectors = buildList {
        if (showAccel && sensorHub.hasAccel) add(SceneVector(snapshot.accel / 9.81, 0.98f, 0.75f, 0.14f, inBodyFrame = true))
        if (showGyro && sensorHub.hasGyro) add(SceneVector(snapshot.gyro / 3.0, 0.13f, 0.83f, 0.93f, inBodyFrame = true))
        if (showMag && sensorHub.hasMag) add(SceneVector(snapshot.mag / 50.0, 0.75f, 0.52f, 0.99f, inBodyFrame = true))
    }

    val sceneState = SceneState(
        bodyRotation = if (frameMode == FrameMode.WORLD) snapshot.worldRotation else SO3.IDENTITY,
        vectors = vectors,
        showGrid = true,
        showUnitSphere = showSphere,
        showWorldAxes = frameMode == FrameMode.WORLD
    )

    Scaffold(
        containerColor = LabColors.Background,
        topBar = {
            TopAppBar(
                title = {
                    Column {
                        Text("Ch 1: Sensor Physics & Frames", fontSize = 16.sp, fontWeight = FontWeight.SemiBold)
                        Text(
                            text = when {
                                activeTab == Chapter1Tab.READ -> "Standalone Textbook • Tap derivations to expand"
                                paused -> "PAUSED — Drag to inspect 3D"
                                else -> "LIVE • Drag to orbit, pinch to zoom"
                            },
                            color = if (activeTab == Chapter1Tab.LAB && paused) LabColors.Accel else LabColors.TextSecondary,
                            fontSize = 11.sp
                        )
                    }
                },
                navigationIcon = {
                    IconButton(onClick = onBack) {
                        Icon(Icons.AutoMirrored.Filled.ArrowBack, contentDescription = "Back")
                    }
                },
                actions = {
                    if (activeTab == Chapter1Tab.LAB) {
                        IconButton(onClick = {
                            paused = !paused
                            sensorHub.paused = paused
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
            // Top Chapter Tab Bar: Read | 3D Sensor Lab
            Row(
                modifier = Modifier
                    .fillMaxWidth()
                    .background(LabColors.Surface)
                    .padding(horizontal = 14.dp, vertical = 8.dp)
                    .clip(RoundedCornerShape(10.dp))
                    .background(LabColors.Background)
                    .border(1.dp, LabColors.Border, RoundedCornerShape(10.dp))
                    .padding(3.dp),
                horizontalArrangement = Arrangement.spacedBy(4.dp)
            ) {
                Chapter1Tab.entries.forEach { tab ->
                    val selected = activeTab == tab
                    Box(
                        modifier = Modifier
                            .weight(1f)
                            .clip(RoundedCornerShape(7.dp))
                            .background(if (selected) LabColors.Accent else Color.Transparent)
                            .clickable { activeTab = tab }
                            .padding(horizontal = 6.dp, vertical = 10.dp),
                        contentAlignment = Alignment.Center
                    ) {
                        Text(
                            text = tab.label,
                            color = if (selected) LabColors.Background else LabColors.TextSecondary,
                            fontSize = 12.5.sp,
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
                    chapter = CHAPTER_1_TEXTBOOK,
                    onOpenLab = { key ->
                        when (key) {
                            "body" -> {
                                frameMode = FrameMode.BODY
                                selectedPlot = PlotChannel.ACCEL
                            }
                            "world" -> {
                                frameMode = FrameMode.WORLD
                                selectedPlot = PlotChannel.ACCEL
                            }
                            "mag" -> {
                                frameMode = FrameMode.BODY
                                selectedPlot = PlotChannel.MAG
                                showMag = true
                            }
                        }
                        activeTab = Chapter1Tab.LAB
                    },
                    visible = activeTab == Chapter1Tab.READ,
                    modifier = Modifier.fillMaxSize()
                )

                if (activeTab == Chapter1Tab.LAB) {
                    Column(
                        modifier = Modifier
                            .fillMaxSize()
                            .padding(horizontal = 14.dp, vertical = 10.dp),
                        verticalArrangement = Arrangement.spacedBy(10.dp)
                    ) {
                        val missingSensors = buildList {
                            if (!sensorHub.hasAccel) add("Accelerometer")
                            if (!sensorHub.hasGyro) add("Gyroscope")
                            if (!sensorHub.hasMag) add("Magnetometer")
                        }
                        if (missingSensors.isNotEmpty()) {
                            SensorAvailabilityBanner(
                                message = "Hardware unavailable on this device: ${missingSensors.joinToString(", ")}"
                            )
                        }

                        // Pinned 3D OpenGL ES 3.0 Viewport (kept outside verticalScroll so SurfaceView never clips)
                        Box(
                            modifier = Modifier
                                .fillMaxWidth()
                                .height(260.dp)
                                .clip(RoundedCornerShape(16.dp))
                                .border(1.dp, LabColors.Border, RoundedCornerShape(16.dp))
                        ) {
                            Viewport3D(
                                sceneState = sceneState,
                                renderer = renderer,
                                modifier = Modifier.fillMaxSize()
                            )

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
                                ModePill("Body {B}", frameMode == FrameMode.BODY) { frameMode = FrameMode.BODY }
                                ModePill("World {W}", frameMode == FrameMode.WORLD) { frameMode = FrameMode.WORLD }
                            }

                            Row(
                                modifier = Modifier
                                    .align(Alignment.BottomStart)
                                    .padding(10.dp)
                                    .background(LabColors.Background.copy(alpha = 0.72f), RoundedCornerShape(8.dp))
                                    .padding(horizontal = 8.dp, vertical = 4.dp),
                                horizontalArrangement = Arrangement.spacedBy(8.dp)
                            ) {
                                Text("+X", color = LabColors.AxisX, fontSize = 10.sp, fontWeight = FontWeight.Bold)
                                Text("+Y", color = LabColors.AxisY, fontSize = 10.sp, fontWeight = FontWeight.Bold)
                                Text("+Z", color = LabColors.AxisZ, fontSize = 10.sp, fontWeight = FontWeight.Bold)
                                if (showAccel) Text("f(g)", color = LabColors.Accel, fontSize = 10.sp, fontWeight = FontWeight.Bold)
                                if (showGyro) Text("ω", color = LabColors.Gyro, fontSize = 10.sp, fontWeight = FontWeight.Bold)
                                if (showMag) Text("B", color = LabColors.Mag, fontSize = 10.sp, fontWeight = FontWeight.Bold)
                            }
                        }

                        // Scrollable controls, equation, readout & oscilloscope beneath the pinned 3D viewport
                        Column(
                            modifier = Modifier
                                .weight(1f)
                                .verticalScroll(rememberScrollState()),
                            verticalArrangement = Arrangement.spacedBy(10.dp)
                        ) {
                            // Vector Visibility Toggle Chips
                            FlowRow(
                                horizontalArrangement = Arrangement.spacedBy(8.dp),
                                verticalArrangement = Arrangement.spacedBy(4.dp)
                            ) {
                                VectorChip("Accel f", showAccel, LabColors.Accel) { showAccel = !showAccel }
                                VectorChip("Gyro ω", showGyro, LabColors.Gyro) { showGyro = !showGyro }
                                VectorChip("Mag B", showMag, LabColors.Mag) { showMag = !showMag }
                                VectorChip("S² Sphere", showSphere, LabColors.Accent) { showSphere = !showSphere }
                            }

                            // Live Signal Selector + LaTeX Equation + Readout + Oscilloscope
                            Column(
                                modifier = Modifier
                                    .fillMaxWidth()
                                    .background(LabColors.Surface, RoundedCornerShape(14.dp))
                                    .border(1.dp, LabColors.Border, RoundedCornerShape(14.dp))
                                    .padding(12.dp),
                                verticalArrangement = Arrangement.spacedBy(10.dp)
                            ) {
                                Row(
                                    modifier = Modifier.fillMaxWidth(),
                                    horizontalArrangement = Arrangement.spacedBy(6.dp)
                                ) {
                                    ChannelTab("Accel (m/s²)", selectedPlot == PlotChannel.ACCEL, LabColors.Accel, Modifier.weight(1f)) {
                                        selectedPlot = PlotChannel.ACCEL
                                    }
                                    ChannelTab("Gyro (rad/s)", selectedPlot == PlotChannel.GYRO, LabColors.Gyro, Modifier.weight(1f)) {
                                        selectedPlot = PlotChannel.GYRO
                                    }
                                    ChannelTab("Mag (μT)", selectedPlot == PlotChannel.MAG, LabColors.Mag, Modifier.weight(1f)) {
                                        selectedPlot = PlotChannel.MAG
                                    }
                                }

                                val (vec, hz, history, yLim, unit) = when (selectedPlot) {
                                    PlotChannel.ACCEL -> PlotDisplay(snapshot.accel, snapshot.accelHz, snapshot.accelHistory, 20f, "m/s²")
                                    PlotChannel.GYRO -> PlotDisplay(snapshot.gyro, snapshot.gyroHz, snapshot.gyroHistory, 6f, "rad/s")
                                    PlotChannel.MAG -> PlotDisplay(snapshot.mag, snapshot.magHz, snapshot.magHistory, 80f, "μT")
                                }

                                val (activeLatex, activeHex) = when (selectedPlot) {
                                    PlotChannel.ACCEL -> """\mathbf{f}_B = R_{WB}^\top(\mathbf{a}_W - \mathbf{g}_W)""" to "#FBBF24"
                                    PlotChannel.GYRO -> """\dot{R}_{WB} = R_{WB}\,[\boldsymbol{\omega}_B]_\times, \quad \boldsymbol{\omega}_B \in \mathbb{R}^3""" to "#22D3EE"
                                    PlotChannel.MAG -> """\mathbf{B}_B = \mathbf{S}_{\text{soft}}\,R_{WB}^\top \mathbf{B}_W + \mathbf{b}_{\text{hard}}""" to "#C084FC"
                                }

                                LatexFormulaCard(latex = activeLatex, accentHex = activeHex)
                                VectorReadoutRow(vec = vec, hz = hz, unit = unit)
                                SignalPlot(samples = history, yLimit = yLim, unit = unit)
                            }

                            Spacer(modifier = Modifier.height(12.dp))
                        }
                    }
                }
            }
        }
    }
}

private data class PlotDisplay(
    val vec: Vec3,
    val hz: Double,
    val history: List<Vec3>,
    val yLim: Float,
    val unit: String
)

@Composable
private fun ModePill(label: String, selected: Boolean, onClick: () -> Unit) {
    Text(
        text = label,
        color = if (selected) LabColors.Background else LabColors.TextSecondary,
        fontSize = 11.5.sp,
        fontWeight = FontWeight.SemiBold,
        modifier = Modifier
            .clip(RoundedCornerShape(7.dp))
            .background(if (selected) LabColors.Accent else Color.Transparent)
            .clickable(onClick = onClick)
            .padding(horizontal = 10.dp, vertical = 5.dp)
    )
}

@Composable
private fun VectorChip(label: String, selected: Boolean, color: Color, onClick: () -> Unit) {
    FilterChip(
        selected = selected,
        onClick = onClick,
        label = { Text(label, fontSize = 12.sp, fontWeight = FontWeight.Medium) },
        colors = FilterChipDefaults.filterChipColors(
            selectedContainerColor = color.copy(alpha = 0.18f),
            selectedLabelColor = color,
            containerColor = LabColors.Surface,
            labelColor = LabColors.TextSecondary
        ),
        border = FilterChipDefaults.filterChipBorder(
            enabled = true,
            selected = selected,
            borderColor = LabColors.Border,
            selectedBorderColor = color.copy(alpha = 0.7f)
        )
    )
}

@Composable
private fun ChannelTab(label: String, selected: Boolean, color: Color, modifier: Modifier, onClick: () -> Unit) {
    Box(
        modifier = modifier
            .clip(RoundedCornerShape(8.dp))
            .background(if (selected) color.copy(alpha = 0.16f) else LabColors.Background)
            .border(1.dp, if (selected) color.copy(alpha = 0.7f) else LabColors.Border, RoundedCornerShape(8.dp))
            .clickable(onClick = onClick)
            .padding(vertical = 7.dp),
        contentAlignment = Alignment.Center
    ) {
        Text(
            text = label,
            color = if (selected) color else LabColors.TextSecondary,
            fontSize = 11.5.sp,
            fontWeight = FontWeight.SemiBold
        )
    }
}

@Composable
private fun VectorReadoutRow(vec: Vec3, hz: Double, unit: String) {
    Row(
        modifier = Modifier.fillMaxWidth(),
        horizontalArrangement = Arrangement.SpaceBetween,
        verticalAlignment = Alignment.CenterVertically
    ) {
        StatCell("X", "%+.2f".format(Locale.US, vec.x), LabColors.AxisX)
        StatCell("Y", "%+.2f".format(Locale.US, vec.y), LabColors.AxisY)
        StatCell("Z", "%+.2f".format(Locale.US, vec.z), LabColors.AxisZ)
        StatCell("‖v‖", "%.2f".format(Locale.US, vec.norm()), LabColors.TextPrimary)
        StatCell("Rate", "${"%.0f".format(Locale.US, hz)} Hz", LabColors.TextSecondary)
    }
}

@Composable
private fun StatCell(label: String, value: String, color: Color) {
    Column(horizontalAlignment = Alignment.CenterHorizontally) {
        Text(label, color = LabColors.TextSecondary, fontSize = 10.sp)
        Text(
            text = value,
            color = color,
            fontSize = 12.5.sp,
            fontFamily = FontFamily.Monospace,
            fontWeight = FontWeight.SemiBold
        )
    }
}
