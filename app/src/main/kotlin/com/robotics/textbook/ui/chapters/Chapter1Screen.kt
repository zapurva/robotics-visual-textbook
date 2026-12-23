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
import androidx.compose.material.icons.automirrored.filled.MenuBook
import androidx.compose.material.icons.filled.Pause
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
import androidx.compose.runtime.DisposableEffect
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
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
import com.robotics.textbook.gl.SceneState
import com.robotics.textbook.gl.SceneVector
import com.robotics.textbook.gl.Viewport3D
import com.robotics.textbook.math.SO3
import com.robotics.textbook.math.Vec3
import com.robotics.textbook.sensors.ImuSensorHub
import com.robotics.textbook.ui.components.LatexFormulaCard
import com.robotics.textbook.ui.components.SignalPlot
import com.robotics.textbook.ui.components.TheorySection
import com.robotics.textbook.ui.components.TheorySheet
import com.robotics.textbook.ui.theme.LabColors

private enum class FrameMode { BODY, WORLD }
private enum class PlotChannel { ACCEL, GYRO, MAG }

private val CHAPTER_1_THEORY = listOf(
    TheorySection(
        heading = "1. Android Body Frame vs. World (ENU) Frame",
        body = """With the phone held upright facing you, the hardware sensor body frame \(\{B\}\) is right-handed: \(+X\) points right (red), \(+Y\) points up along the screen (green), and \(+Z\) points straight out of the screen (blue). The World frame \(\{W\}\) follows ENU (East–North–Up), where gravity points along \(-Z\)."""
    ),
    TheorySection(
        heading = "2. Specific Force & the Equivalence Principle",
        equation = """\mathbf{f}_B = R_{WB}^\top \left(\mathbf{a}_W - \mathbf{g}_W\right), \qquad \mathbf{g}_W = \begin{bmatrix} 0 \\ 0 \\ -9.81 \end{bmatrix}\text{ m/s}^2""",
        body = """A MEMS accelerometer measures specific force (proper acceleration), not gravity directly. When the phone rests flat on a table (\(\mathbf{a}_W = \mathbf{0}\)), the table exerts an upward normal force so the sensor reads \(\mathbf{f}_B = [0,\, 0,\, +9.81]^\top\text{ m/s}^2\) along \(+Z\). Toggle between Body Frame and World Frame while tilting the phone to see \(\mathbf{f}_B\) sweep across the unit sphere \(S^2\) while \(R_{WB}\mathbf{f}_B\) stays locked upward."""
    ),
    TheorySection(
        heading = "3. Angular Velocity in the Lie Algebra so(3)",
        equation = """\dot{R}_{WB} = R_{WB}\,[\boldsymbol{\omega}_B]_\times, \qquad [\boldsymbol{\omega}]_\times = \begin{bmatrix} 0 & -\omega_z & \omega_y \\ \omega_z & 0 & -\omega_x \\ -\omega_y & \omega_x & 0 \end{bmatrix} \in \mathfrak{so}(3)""",
        body = """The gyroscope measures instantaneous angular velocity \(\boldsymbol{\omega}_B \in \mathbb{R}^3\) expressed in the body frame (rad/s). By the right-hand rule, twisting the phone counter-clockwise on a table produces a positive \(+Z\) cyan arrow. In Chapter 2 we integrate \(\boldsymbol{\omega}_B\) directly on the manifold \(SO(3)\) via the exponential map \(\exp([\boldsymbol{\omega}_B]_\times \Delta t)\)."""
    ),
    TheorySection(
        heading = "4. Geomagnetic Field & Dip Angle",
        equation = """\mathbf{B}_B = R_{WB}^\top \mathbf{B}_W + \mathbf{b}_{\text{hard}} + \mathbf{S}_{\text{soft}}\,\mathbf{B}_{\text{local}}""",
        body = """Earth's magnetic field (\(\approx 30\text{–}60\,\mu\text{T}\)) does not lie flat along the horizon — it dips downward or upward depending on latitude (magnetic inclination). Bring the phone near a laptop or magnet to watch the purple vector bend and stretch well outside the unit sphere."""
    ),
    TheorySection(
        heading = "Try These Experiments Now",
        body = """• Experiment A (Tilt): In Body Frame mode, tilt the phone slowly; watch the amber specific-force arrow stay on the unit sphere (\(\|\mathbf{f}_B\| \approx 9.81\text{ m/s}^2\)).
• Experiment B (Equivalence): Slide the phone briskly across a flat table — \(\mathbf{f}_B\) tilts away from \(+Z\) even though the phone stayed level! Tap Pause mid-motion and orbit the 3D view.
• Experiment C (World Frame): Switch to World Frame and rotate the phone in your hand — the phone model mirrors your hand while \(R_{WB}\mathbf{f}_B\) stays pointing straight up."""
    )
)

@OptIn(ExperimentalMaterial3Api::class, ExperimentalLayoutApi::class)
@Composable
fun Chapter1Screen(onBack: () -> Unit) {
    val context = LocalContext.current
    val sensorHub = remember { ImuSensorHub(context) }
    val renderer = remember { GlSceneRenderer() }

    val snapshot by sensorHub.snapshot.collectAsState()

    var paused by remember { mutableStateOf(false) }
    var frameMode by remember { mutableStateOf(FrameMode.BODY) }
    var showAccel by remember { mutableStateOf(true) }
    var showGyro by remember { mutableStateOf(true) }
    var showMag by remember { mutableStateOf(true) }
    var showSphere by remember { mutableStateOf(true) }
    var selectedPlot by remember { mutableStateOf(PlotChannel.ACCEL) }
    var showTheory by remember { mutableStateOf(false) }

    DisposableEffect(sensorHub) {
        sensorHub.start()
        onDispose { sensorHub.stop() }
    }

    // Build live 3D vector list (normalized nicely to unit-sphere scale)
    val vectors = buildList {
        if (showAccel) {
            // 1g = 9.81 m/s^2 -> length 1.0 on unit sphere
            add(SceneVector(snapshot.accel / 9.81, 0.98f, 0.75f, 0.14f, inBodyFrame = true))
        }
        if (showGyro) {
            // 3.0 rad/s -> length 1.0
            add(SceneVector(snapshot.gyro / 3.0, 0.13f, 0.83f, 0.93f, inBodyFrame = true))
        }
        if (showMag) {
            // 50 uT -> length 1.0
            add(SceneVector(snapshot.mag / 50.0, 0.75f, 0.52f, 0.99f, inBodyFrame = true))
        }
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
                            text = if (paused) "PAUSED — Drag to inspect 3D" else "LIVE • Drag to orbit, pinch to zoom",
                            color = if (paused) LabColors.Accel else LabColors.TextSecondary,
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
                    IconButton(onClick = {
                        paused = !paused
                        sensorHub.paused = paused
                    }) {
                        Icon(
                            if (paused) Icons.Default.PlayArrow else Icons.Default.Pause,
                            contentDescription = if (paused) "Resume" else "Pause",
                            tint = if (paused) LabColors.Accel else LabColors.TextPrimary
                        )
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
            // 3D OpenGL ES 3.0 Viewport with HUD overlay
            Box(
                modifier = Modifier
                    .fillMaxWidth()
                    .height(300.dp)
                    .clip(RoundedCornerShape(16.dp))
                    .border(1.dp, LabColors.Border, RoundedCornerShape(16.dp))
            ) {
                Viewport3D(
                    sceneState = sceneState,
                    renderer = renderer,
                    modifier = Modifier.fillMaxSize()
                )

                // Top-left Frame Mode Switcher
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

                // Bottom-left Legend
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

            // Live Signal Selector + Readout + Oscilloscope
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
                    PlotChannel.MAG -> """\mathbf{B}_B = R_{WB}^\top \mathbf{B}_W + \mathbf{b}_{\text{hard}}""" to "#C084FC"
                }

                LatexFormulaCard(latex = activeLatex, accentHex = activeHex)
                VectorReadoutRow(vec = vec, hz = hz, unit = unit)
                SignalPlot(samples = history, yLimit = yLim, unit = unit)
            }

            Spacer(modifier = Modifier.height(12.dp))
        }
    }

    if (showTheory) {
        TheorySheet(
            title = "Chapter 1 — Sensor Physics & Frames",
            sections = CHAPTER_1_THEORY,
            onDismiss = { showTheory = false }
        )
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
        StatCell("X", "%+.2f".format(vec.x), LabColors.AxisX)
        StatCell("Y", "%+.2f".format(vec.y), LabColors.AxisY)
        StatCell("Z", "%+.2f".format(vec.z), LabColors.AxisZ)
        StatCell("‖v‖", "%.2f".format(vec.norm()), LabColors.TextPrimary)
        StatCell("Rate", "${"%.0f".format(hz)} Hz", LabColors.TextSecondary)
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
