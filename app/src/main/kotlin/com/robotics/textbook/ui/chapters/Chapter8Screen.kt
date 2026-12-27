package com.robotics.textbook.ui.chapters

import android.graphics.SurfaceTexture
import android.view.TextureView
import androidx.compose.foundation.Canvas
import androidx.compose.foundation.Image
import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.gestures.detectDragGestures
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.aspectRatio
import androidx.compose.foundation.layout.defaultMinSize
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.selection.selectable
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.Button
import androidx.compose.material3.ButtonDefaults
import androidx.compose.material3.Icon
import androidx.compose.material3.IconButton
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.Slider
import androidx.compose.material3.SliderDefaults
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.DisposableEffect
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableFloatStateOf
import androidx.compose.runtime.mutableIntStateOf
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.rememberUpdatedState
import androidx.compose.runtime.saveable.rememberSaveable
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.Path
import androidx.compose.ui.graphics.PathEffect
import androidx.compose.ui.graphics.asImageBitmap
import androidx.compose.ui.graphics.drawscope.Stroke
import androidx.compose.ui.input.pointer.pointerInput
import androidx.compose.ui.layout.ContentScale
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.semantics.Role
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.style.TextOverflow
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import androidx.compose.ui.viewinterop.AndroidView
import androidx.lifecycle.Lifecycle
import androidx.lifecycle.LifecycleEventObserver
import androidx.lifecycle.compose.LocalLifecycleOwner
import androidx.lifecycle.viewModelScope
import androidx.lifecycle.viewmodel.compose.viewModel
import com.robotics.textbook.camera.Camera2Controller
import com.robotics.textbook.camera.CameraPermissionPromptCard
import com.robotics.textbook.camera.CameraPermissionState
import com.robotics.textbook.camera.rememberCameraPermissionState
import com.robotics.textbook.math.CalibrationLmResult
import com.robotics.textbook.math.CameraCalibration
import com.robotics.textbook.math.CameraIntrinsics
import com.robotics.textbook.math.DistortionCoeffs
import com.robotics.textbook.math.GrayImage
import com.robotics.textbook.math.ImageFeatures
import com.robotics.textbook.math.PlanarCalibrationView
import com.robotics.textbook.math.Vec2
import com.robotics.textbook.math.Vec3
import com.robotics.textbook.math.ZhangClosedFormResult
import com.robotics.textbook.ui.components.ChapterLabShell
import com.robotics.textbook.ui.components.LatexFormulaCard
import com.robotics.textbook.ui.theme.LabColors
import com.robotics.textbook.ui.theme.LabIcons
import com.robotics.textbook.ui.theme.fmt
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.distinctUntilChanged
import kotlinx.coroutines.flow.map
import kotlinx.coroutines.launch
import kotlinx.coroutines.withContext
import kotlin.math.abs
import kotlin.math.hypot
import kotlin.math.max

private const val MAX_CALIB_VIEWS = 15
private const val MAX_ROT_PAIRS = 12

private enum class Chapter8Tab(val label: String) {
    READ("Read"),
    SANDBOX("Virtual Rig"),
    CAMERA_LAB("Camera2 Lab")
}

private enum class LiveCalibMode(val label: String) {
    ANY_PLANE("Any Plane"),
    CHECKERBOARD("Checkerboard"),
    PURE_ROTATION("Pure Rotation")
}

private enum class CalibPlaneAspect(val label: String, val w: Double, val h: Double) {
    A4("A4", 1.0, 1.414),
    BOOK("Book", 1.0, 1.50),
    CARD("Card", 1.586, 1.0),
    SQUARE("1:1", 1.0, 1.0)
}

private enum class CheckerGridSize(val label: String, val cols: Int, val rows: Int) {
    GRID_6X4("6×4 inner (24 pts)", 6, 4),
    GRID_7X5("7×5 inner (35 pts)", 7, 5)
}

private data class SandboxRunState(
    val zhang: ZhangClosedFormResult?,
    val lm: CalibrationLmResult?,
    val solvedViews: List<PlanarCalibrationView> = emptyList()
)

@Composable
fun Chapter8Screen(onBack: () -> Unit) {
    val context = LocalContext.current
    val labVm: Chapter8LabViewModel = viewModel()
    var activeTab by rememberSaveable { mutableStateOf(Chapter8Tab.READ) }

    val cameraController = remember { Camera2Controller(context) }
    val cameraPermState = rememberCameraPermissionState()

    var sandboxResetTrigger by remember { mutableIntStateOf(0) }

    val subtitle = when (activeTab) {
        Chapter8Tab.READ -> "Track 2 • Zhang IAC ω, Schur-LM & Self-Calibration"
        Chapter8Tab.SANDBOX -> "Virtual 7×5 Rig • Degeneracies & Nonlinear k₁/k₂ Refinement"
        Chapter8Tab.CAMERA_LAB -> "3 Live Modes • Any Plane, Checkerboard & Pure Rotation"
    }

    ChapterLabShell(
        title = "Ch 8: Camera Calibration",
        subtitle = subtitle,
        onBack = onBack,
        tabLabels = Chapter8Tab.entries.map { it.label },
        selectedTabIndex = activeTab.ordinal,
        onSelectTab = { activeTab = Chapter8Tab.entries[it] },
        chapter = CHAPTER_8_TEXTBOOK,
        onOpenLab = { key ->
            when (key) {
                "sandbox" -> activeTab = Chapter8Tab.SANDBOX
                "camera_lab" -> activeTab = Chapter8Tab.CAMERA_LAB
            }
        },
        isReadTab = activeTab == Chapter8Tab.READ,
        topBarActions = {
            if (activeTab == Chapter8Tab.SANDBOX) {
                IconButton(onClick = { sandboxResetTrigger++ }) {
                    Icon(LabIcons.RestartAlt, contentDescription = "Reset Virtual Rig")
                }
            }
        }
    ) {
        when (activeTab) {
            Chapter8Tab.SANDBOX -> VirtualCalibrationRigSandbox(resetTrigger = sandboxResetTrigger)
            Chapter8Tab.CAMERA_LAB -> LiveCalibrationCameraLab(
                vm = labVm,
                controller = cameraController,
                permissionState = cameraPermState
            )
            Chapter8Tab.READ -> Unit
        }
    }
}

// =================================================================================================
// TAB 2: VIRTUAL CALIBRATION RIG SANDBOX
// =================================================================================================

@Composable
private fun VirtualCalibrationRigSandbox(resetTrigger: Int) {
    val sensorW = 600
    val sensorH = 420
    val cols = 7
    val rows = 5
    val boardPts = remember { CameraCalibration.generateCheckerboardPlane(cols, rows, 1.0) }

    // Ground-truth virtual camera controls
    var focalMm by rememberSaveable { mutableFloatStateOf(28f) }
    var trueK1 by rememberSaveable { mutableFloatStateOf(-0.20f) }
    var noiseStdPx by rememberSaveable { mutableFloatStateOf(0.25f) }

    // Aiming sliders for next captured virtual board pose
    var yawDeg by rememberSaveable { mutableFloatStateOf(24f) }
    var pitchDeg by rememberSaveable { mutableFloatStateOf(-16f) }

    val trueK = remember(focalMm) {
        CameraIntrinsics.fromFocalMm(
            focalMm = focalMm.toDouble(),
            sensorWidthMm = 36.0,
            sensorHeightMm = 36.0 * (sensorH.toDouble() / sensorW),
            widthPx = sensorW,
            heightPx = sensorH
        )
    }
    val trueDist = remember(trueK1) {
        DistortionCoeffs(k1 = trueK1.toDouble(), k2 = (-0.30 * trueK1).toDouble())
    }

    var capturedViews by remember { mutableStateOf<List<PlanarCalibrationView>>(emptyList()) }
    var runState by remember { mutableStateOf(SandboxRunState(null, null, emptyList())) }
    var isDegeneratePreset by remember { mutableStateOf(false) }

    // Helper to populate 5 varied 3D views
    fun buildVariedFive(): List<PlanarCalibrationView> {
        val rng = java.util.Random(42L + (focalMm * 10).toLong())
        val cfgs = listOf(
            listOf(28.0, 14.0, 6.0, 0.0, 0.0, 11.0),
            listOf(-26.0, 20.0, -8.0, 0.6, -0.4, 11.6),
            listOf(16.0, -28.0, 14.0, -0.5, 0.5, 10.8),
            listOf(-22.0, -20.0, -14.0, 0.4, 0.3, 12.0),
            listOf(10.0, 30.0, -12.0, -0.4, -0.4, 11.2)
        )
        return cfgs.mapNotNull { c ->
            CameraCalibration.buildSyntheticView(
                planePoints = boardPts,
                intrinsics = trueK,
                distortion = trueDist,
                yawDeg = c[0], pitchDeg = c[1], rollDeg = c[2],
                translation = Vec3(c[3], c[4], c[5]),
                noiseStdPx = noiseStdPx.toDouble(),
                random = rng
            )?.first
        }
    }

    // Initialize with 5 varied views when ground-truth sliders or resetTrigger change
    LaunchedEffect(trueK, trueDist, noiseStdPx, resetTrigger) {
        isDegeneratePreset = false
        capturedViews = buildVariedFive()
    }

    // Solve Zhang + Schur-LM off the main thread whenever capturedViews changes
    LaunchedEffect(capturedViews) {
        val viewsSnapshot = capturedViews.toList()
        if (viewsSnapshot.size < 3) {
            runState = SandboxRunState(null, null, viewsSnapshot)
        } else {
            runState = withContext(Dispatchers.Default) {
                val z = CameraCalibration.solveZhangClosedForm(viewsSnapshot, sensorW, sensorH, zeroSkew = true)
                val lm = if (z != null && !z.isDegenerate) {
                    CameraCalibration.refineLevenbergMarquardt(
                        views = viewsSnapshot,
                        initialIntrinsics = z.intrinsics,
                        initialPoses = z.poses,
                        refineDistortion = true,
                        maxIterations = 30
                    )
                } else null
                SandboxRunState(z, lm, viewsSnapshot)
            }
        }
    }

    // Live preview of the aimed checkerboard before capture
    val previewView = remember(trueK, trueDist, yawDeg, pitchDeg) {
        CameraCalibration.buildSyntheticView(
            planePoints = boardPts,
            intrinsics = trueK,
            distortion = trueDist,
            yawDeg = yawDeg.toDouble(),
            pitchDeg = pitchDeg.toDouble(),
            rollDeg = (yawDeg * 0.2).toDouble(),
            translation = Vec3(0.0, 0.0, 11.0),
            noiseStdPx = 0.0
        )?.first
    }

    Column(
        modifier = Modifier
            .fillMaxSize()
            .verticalScroll(rememberScrollState())
            .padding(horizontal = 14.dp, vertical = 10.dp),
        verticalArrangement = Arrangement.spacedBy(10.dp)
    ) {
        // Virtual Sensor Canvas
        Box(
            modifier = Modifier
                .fillMaxWidth()
                .aspectRatio(sensorW.toFloat() / sensorH.toFloat())
                .clip(RoundedCornerShape(16.dp))
                .background(LabColors.Background)
                .border(1.dp, LabColors.Border, RoundedCornerShape(16.dp))
        ) {
            Canvas(modifier = Modifier.fillMaxSize()) {
                val sx = size.width / sensorW.toFloat()
                val sy = size.height / sensorH.toFloat()

                // Sensor optical axis crosshair
                drawLine(LabColors.Border, Offset(size.width * 0.5f, 0f), Offset(size.width * 0.5f, size.height), 1f)
                drawLine(LabColors.Border, Offset(0f, size.height * 0.5f), Offset(size.width, size.height * 0.5f), 1f)

                // Faint outlines of previously captured views
                capturedViews.forEach { v ->
                    val corners = listOf(v.imagePoints[0], v.imagePoints[cols - 1], v.imagePoints[cols * rows - 1], v.imagePoints[(rows - 1) * cols])
                    for (i in 0 until 4) {
                        val a = corners[i]
                        val b = corners[(i + 1) % 4]
                        drawLine(
                            color = LabColors.Accent.copy(alpha = 0.25f),
                            start = Offset((a.x * sx).toFloat(), (a.y * sy).toFloat()),
                            end = Offset((b.x * sx).toFloat(), (b.y * sy).toFloat()),
                            strokeWidth = 1.6f
                        )
                    }
                }

                // Active aimed checkerboard grid (shows radial barrel/pincushion bowing!)
                previewView?.let { pv ->
                    for (r in 0 until rows) {
                        for (c in 0 until cols - 1) {
                            val a = pv.imagePoints[r * cols + c]
                            val b = pv.imagePoints[r * cols + c + 1]
                            drawLine(
                                color = LabColors.Accel.copy(alpha = 0.7f),
                                start = Offset((a.x * sx).toFloat(), (a.y * sy).toFloat()),
                                end = Offset((b.x * sx).toFloat(), (b.y * sy).toFloat()),
                                strokeWidth = 1.6f
                            )
                        }
                    }
                    for (c in 0 until cols) {
                        for (r in 0 until rows - 1) {
                            val a = pv.imagePoints[r * cols + c]
                            val b = pv.imagePoints[(r + 1) * cols + c]
                            drawLine(
                                color = LabColors.Accel.copy(alpha = 0.7f),
                                start = Offset((a.x * sx).toFloat(), (a.y * sy).toFloat()),
                                end = Offset((b.x * sx).toFloat(), (b.y * sy).toFloat()),
                                strokeWidth = 1.6f
                            )
                        }
                    }
                    pv.imagePoints.forEach { p ->
                        drawCircle(LabColors.Accel, radius = 3.2f, center = Offset((p.x * sx).toFloat(), (p.y * sy).toFloat()))
                    }
                }

                // Draw amplified (10x) reprojection error vectors on view 0 using paired solvedViews
                val z = runState.zhang
                val lm = runState.lm
                val v0 = runState.solvedViews.firstOrNull()
                val p0Z = z?.poses?.firstOrNull()
                if (v0 != null && z != null && p0Z != null) {
                    val p0Lm = lm?.poses?.firstOrNull()
                    for (j in v0.planePoints.indices) {
                        val obs = v0.imagePoints[j]
                        val projZ = z.intrinsics.projectWorld(Vec3(v0.planePoints[j].x, v0.planePoints[j].y, 0.0), p0Z)
                        if (projZ != null) {
                            val o = Offset((obs.x * sx).toFloat(), (obs.y * sy).toFloat())
                            val errZ = (projZ - obs) * 10.0
                            drawLine(
                                color = LabColors.Danger.copy(alpha = 0.85f),
                                start = o,
                                end = Offset(((obs.x + errZ.x) * sx).toFloat(), ((obs.y + errZ.y) * sy).toFloat()),
                                strokeWidth = 2.0f
                            )
                        }
                        if (lm != null && p0Lm != null) {
                            val projLm = lm.intrinsics.projectWorld(
                                Vec3(v0.planePoints[j].x, v0.planePoints[j].y, 0.0),
                                p0Lm,
                                lm.distortion
                            )
                            if (projLm != null) {
                                val o = Offset((obs.x * sx).toFloat(), (obs.y * sy).toFloat())
                                val errL = (projLm - obs) * 10.0
                                drawLine(
                                    color = LabColors.Success,
                                    start = o,
                                    end = Offset(((obs.x + errL.x) * sx).toFloat(), ((obs.y + errL.y) * sy).toFloat()),
                                    strokeWidth = 2.4f
                                )
                            }
                        }
                    }
                }
            }

            // Legend Pill
            Row(
                modifier = Modifier
                    .align(Alignment.BottomStart)
                    .padding(8.dp)
                    .background(LabColors.Background.copy(alpha = 0.82f), RoundedCornerShape(8.dp))
                    .padding(horizontal = 8.dp, vertical = 4.dp),
                horizontalArrangement = Arrangement.spacedBy(8.dp)
            ) {
                Text("${capturedViews.size} views", color = LabColors.Accent, fontSize = 10.sp, fontWeight = FontWeight.Bold)
                Text("─ Zhang err×10", color = LabColors.DangerText, fontSize = 10.sp, fontWeight = FontWeight.Bold)
                Text("─ LM err×10", color = LabColors.Success, fontSize = 10.sp, fontWeight = FontWeight.Bold)
            }
        }

        LatexFormulaCard(
            latex = """V\mathbf{b}=\mathbf{0},\;\omega=K^{-\top}K^{-1} \;\xrightarrow{\text{Schur LM}}\; \min \sum \|\pi(R_i\mathbf{P}_j+\mathbf{t}_i; K,k_1,k_2)-\mathbf{u}_{ij}\|^2""",
            accentHex = "#38BDF8"
        )

        // Action Preset Row
        Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(6.dp)) {
            Button(
                onClick = {
                    val rng = java.util.Random(System.nanoTime())
                    val v = CameraCalibration.buildSyntheticView(
                        planePoints = boardPts,
                        intrinsics = trueK,
                        distortion = trueDist,
                        yawDeg = yawDeg.toDouble(),
                        pitchDeg = pitchDeg.toDouble(),
                        rollDeg = (yawDeg * 0.2).toDouble(),
                        translation = Vec3(0.0, 0.0, 11.0),
                        noiseStdPx = noiseStdPx.toDouble(),
                        random = rng
                    )?.first
                    if (v != null) {
                        isDegeneratePreset = false
                        capturedViews = (capturedViews + v).takeLast(MAX_CALIB_VIEWS)
                    }
                },
                modifier = Modifier.weight(1f),
                shape = RoundedCornerShape(10.dp),
                colors = ButtonDefaults.buttonColors(containerColor = LabColors.Accent, contentColor = LabColors.Background)
            ) {
                Text("+ Capture", fontSize = 11.5.sp, fontWeight = FontWeight.Bold)
            }
            OutlinedButton(
                onClick = {
                    isDegeneratePreset = false
                    capturedViews = buildVariedFive()
                },
                modifier = Modifier.weight(1f),
                shape = RoundedCornerShape(10.dp)
            ) {
                Text("5 Varied", fontSize = 11.5.sp, color = LabColors.Success)
            }
            OutlinedButton(
                onClick = {
                    // Pure parallel translations -> identical R_i -> V loses rank!
                    val rng = java.util.Random(77L)
                    isDegeneratePreset = true
                    capturedViews = listOf(
                        Vec3(-0.7, -0.5, 10.5),
                        Vec3(0.6, -0.4, 11.2),
                        Vec3(0.1, 0.6, 10.2),
                        Vec3(-0.3, 0.2, 11.8)
                    ).mapNotNull { t ->
                        CameraCalibration.buildSyntheticView(
                            planePoints = boardPts,
                            intrinsics = trueK,
                            distortion = trueDist,
                            yawDeg = 18.0, pitchDeg = 10.0, rollDeg = 0.0,
                            translation = t,
                            noiseStdPx = noiseStdPx.toDouble(),
                            random = rng
                        )?.first
                    }
                },
                modifier = Modifier.weight(1f),
                shape = RoundedCornerShape(10.dp)
            ) {
                Text("Parallel!", fontSize = 11.5.sp, color = LabColors.DangerText)
            }
        }

        // Results Comparison Card
        Column(
            modifier = Modifier
                .fillMaxWidth()
                .background(LabColors.Surface, RoundedCornerShape(14.dp))
                .border(1.dp, LabColors.Border, RoundedCornerShape(14.dp))
                .padding(14.dp),
            verticalArrangement = Arrangement.spacedBy(8.dp)
        ) {
            val z = runState.zhang
            val lm = runState.lm

            // Conditioning / Degeneracy banner
            val isBad = z != null && (z.isDegenerate || isDegeneratePreset)
            val statusTextColor = when {
                z == null -> LabColors.TextSecondary
                isBad -> LabColors.DangerText
                else -> LabColors.Success
            }
            val statusBgColor = when {
                z == null -> LabColors.TextSecondary
                isBad -> LabColors.Danger
                else -> LabColors.Success
            }
            val statusText = when {
                capturedViews.size < 3 -> "Capture at least 3 tilted views to solve Vb = 0"
                z == null -> "DEGENERATE: ω not positive definite — vary plane tilt!"
                z.isDegenerate -> "DEGENERATE (Parallel Planes!): κ(V) = ${fmt("%.1e", z.iacConditionNumber)} — V lost rank!"
                else -> "Well-Conditioned IAC: κ(V) = ${fmt("%.1f", z.iacConditionNumber)} (${lm?.iterations ?: 0} LM iters)"
            }
            Text(
                text = statusText,
                color = statusTextColor,
                fontSize = 11.5.sp,
                fontWeight = FontWeight.Bold,
                modifier = Modifier
                    .fillMaxWidth()
                    .background(statusBgColor.copy(alpha = 0.12f), RoundedCornerShape(8.dp))
                    .padding(horizontal = 10.dp, vertical = 6.dp)
            )

            // Parameter Comparison Table
            if (z != null) {
                ComparisonHeaderRow("Param", "Truth", "Zhang IAC", "Schur-LM")
                ComparisonValueRow("fx (px)", fmt("%.1f", trueK.fx), fmt("%.1f", z.intrinsics.fx), lm?.let { fmt("%.1f", it.intrinsics.fx) } ?: "—")
                ComparisonValueRow("fy (px)", fmt("%.1f", trueK.fy), fmt("%.1f", z.intrinsics.fy), lm?.let { fmt("%.1f", it.intrinsics.fy) } ?: "—")
                ComparisonValueRow("cx (px)", fmt("%.1f", trueK.cx), fmt("%.1f", z.intrinsics.cx), lm?.let { fmt("%.1f", it.intrinsics.cx) } ?: "—")
                ComparisonValueRow("cy (px)", fmt("%.1f", trueK.cy), fmt("%.1f", z.intrinsics.cy), lm?.let { fmt("%.1f", it.intrinsics.cy) } ?: "—")
                ComparisonValueRow("k₁", fmt("%.3f", trueDist.k1), "0.000", lm?.let { fmt("%.3f", it.distortion.k1) } ?: "—")
                ComparisonValueRow("k₂", fmt("%.3f", trueDist.k2), "0.000", lm?.let { fmt("%.3f", it.distortion.k2) } ?: "—")
                ComparisonValueRow(
                    "RMS (px)",
                    "σ=${fmt("%.2f", noiseStdPx)}",
                    fmt("%.2f", z.rmsReprojectionPx),
                    lm?.let { fmt("%.2f", it.finalRmsPx) } ?: "—",
                    highlightLast = true
                )

                // LM Convergence Sparkline
                if (lm != null && lm.rmsHistory.size >= 2) {
                    LmSparkline(history = lm.rmsHistory)
                }
            }
        }

        // Virtual Lens & Board Aim Sliders
        Column(
            modifier = Modifier
                .fillMaxWidth()
                .background(LabColors.Surface, RoundedCornerShape(14.dp))
                .border(1.dp, LabColors.Border, RoundedCornerShape(14.dp))
                .padding(14.dp),
            verticalArrangement = Arrangement.spacedBy(6.dp)
        ) {
            Text("Ground-Truth Lens & Next Board Pose", color = LabColors.Accent, fontSize = 12.sp, fontWeight = FontWeight.Bold)
            LabeledSlider8("Focal Length f", "${fmt("%.0f", focalMm)} mm", focalMm, 18f..50f, LabColors.Accent) { focalMm = it }
            LabeledSlider8("Barrel/Pincushion k₁", fmt("%+.2f", trueK1), trueK1, -0.35f..0.20f, LabColors.Accel) { trueK1 = it }
            LabeledSlider8("Corner Noise σ", "${fmt("%.2f", noiseStdPx)} px", noiseStdPx, 0f..1.2f, LabColors.Gyro) { noiseStdPx = it }
            LabeledSlider8("Next Board Yaw", "${fmt("%+.0f", yawDeg)}°", yawDeg, -40f..40f, LabColors.Success) { yawDeg = it }
            LabeledSlider8("Next Board Pitch", "${fmt("%+.0f", pitchDeg)}°", pitchDeg, -40f..40f, LabColors.Success) { pitchDeg = it }

            OutlinedButton(
                onClick = { capturedViews = emptyList() },
                modifier = Modifier.fillMaxWidth(),
                shape = RoundedCornerShape(10.dp)
            ) {
                Text("Clear Captured Views", fontSize = 12.sp, color = LabColors.TextSecondary)
            }
        }
        Spacer(modifier = Modifier.height(14.dp))
    }
}

@Composable
private fun LmSparkline(history: List<Double>) {
    Column(
        modifier = Modifier
            .fillMaxWidth()
            .background(LabColors.Background, RoundedCornerShape(8.dp))
            .border(1.dp, LabColors.Border, RoundedCornerShape(8.dp))
            .padding(8.dp),
        verticalArrangement = Arrangement.spacedBy(4.dp)
    ) {
        Text(
            text = "Schur-LM Convergence: ${fmt("%.2f", history.first())} px → ${fmt("%.2f", history.last())} px (${history.size - 1} steps)",
            color = LabColors.Success,
            fontSize = 10.5.sp,
            fontFamily = FontFamily.Monospace,
            fontWeight = FontWeight.SemiBold
        )
        Canvas(modifier = Modifier.fillMaxWidth().height(42.dp)) {
            val maxV = history.maxOrNull()?.coerceAtLeast(0.1) ?: 1.0
            val minV = 0.0
            val path = Path()
            history.forEachIndexed { idx, v ->
                val x = (idx.toFloat() / (history.size - 1).coerceAtLeast(1)) * size.width
                val y = size.height - ((v - minV) / (maxV - minV)).toFloat() * (size.height - 6f) - 3f
                if (idx == 0) path.moveTo(x, y) else path.lineTo(x, y)
                drawCircle(LabColors.Success, radius = 2.6f, center = Offset(x, y))
            }
            drawPath(path, color = LabColors.Success, style = Stroke(width = 2.2f))
        }
    }
}

// =================================================================================================
// TAB 3: 3-MODE LIVE CAMERA2 CALIBRATION LAB
// =================================================================================================

@Composable
private fun LiveCalibrationCameraLab(
    vm: Chapter8LabViewModel,
    controller: Camera2Controller,
    permissionState: CameraPermissionState
) {
    val lifecycleOwner = LocalLifecycleOwner.current
    val hasPermission = permissionState.hasPermission
    LaunchedEffect(controller) {
        controller.ensureProfileLoaded()
    }
    val profile by controller.profileState.collectAsState()
    val isStreaming by remember(controller) {
        controller.telemetry.map { it.streaming }.distinctUntilChanged()
    }.collectAsState(initial = false)

    var mode by rememberSaveable { mutableStateOf(LiveCalibMode.ANY_PLANE) }
    var textureViewRef by remember { mutableStateOf<TextureView?>(null) }
    var surfaceTexRef by remember { mutableStateOf<SurfaceTexture?>(null) }

    // --- Shared Frozen-Frame State for Any Plane & Checkerboard (ViewModel-backed) ---
    var frozenBitmap by vm.frozenBitmapState
    val frozenImageBitmap = remember(frozenBitmap) { frozenBitmap?.asImageBitmap() }
    var frozenGray by vm.frozenGrayState
    var dragCorners by vm.dragCornersState
    var activeHandle by remember { mutableIntStateOf(-1) }

    // --- Mode 1: Any Plane ---
    var planeAspect by rememberSaveable { mutableStateOf(CalibPlaneAspect.A4) }
    var anyPlaneViews by vm.anyPlaneViewsState
    var anyPlaneZhang by vm.anyPlaneZhangState
    var anyPlaneLm by vm.anyPlaneLmState

    // --- Mode 2: Guided Checkerboard ---
    var checkerGrid by rememberSaveable { mutableStateOf(CheckerGridSize.GRID_6X4) }
    var snappedCorners by vm.snappedCornersState
    var isSnapping by remember { mutableStateOf(false) }
    var checkerViews by vm.checkerViewsState
    var checkerZhang by vm.checkerZhangState
    var checkerLm by vm.checkerLmState

    // --- Mode 3: Pure Rotation Feature Self-Calibration ---
    var anchorGray by vm.anchorGrayState
    var anchorFeatures by vm.anchorFeaturesState
    var rotPairs by vm.rotPairsState
    var latestPairPreviewBitmap by vm.latestPairPreviewBitmapState
    var pureRotResult by vm.pureRotResultState
    var isProcessingRot by remember { mutableStateOf(false) }
    var rotStatusMsg by vm.rotStatusMsgState

    val captureW = 600
    val captureH = 800
    val rotW = 300
    val rotH = 400
    val factoryK600 = remember(profile) { profile.intrinsicsForDisplay(captureW, captureH) }
    val factoryK300 = remember(profile) { profile.intrinsicsForDisplay(rotW, rotH) }
    val factoryDistDisplay = remember(profile) { profile.distortionForDisplay() }

    // Stream live Camera2 whenever we are NOT reviewing a frozen frame (in Pure Rotation, always stream live preview!)
    val shouldStreamCamera = hasPermission && (mode == LiveCalibMode.PURE_ROTATION || frozenBitmap == null)
    DisposableEffect(lifecycleOwner, shouldStreamCamera) {
        val observer = LifecycleEventObserver { _, event ->
            when (event) {
                Lifecycle.Event.ON_RESUME -> {
                    val st = surfaceTexRef
                    if (shouldStreamCamera && st != null) controller.start(st)
                }
                Lifecycle.Event.ON_PAUSE -> controller.stop()
                else -> Unit
            }
        }
        lifecycleOwner.lifecycle.addObserver(observer)
        if (!shouldStreamCamera) controller.stop()
        onDispose {
            lifecycleOwner.lifecycle.removeObserver(observer)
            controller.stop()
        }
    }

    // Structured grayscale conversion tied to (frozenBitmap, mode) so Retake/mode switch cancels stale work
    LaunchedEffect(frozenBitmap, mode) {
        val bmp = frozenBitmap
        if (bmp == null || mode != LiveCalibMode.CHECKERBOARD) {
            frozenGray = null
            snappedCorners = null
        } else {
            frozenGray = withContext(Dispatchers.Default) {
                val w = bmp.width
                val h = bmp.height
                val px = IntArray(w * h)
                bmp.getPixels(px, 0, w, 0, 0, w, h)
                GrayImage.fromArgbPixels(px, w, h)
            }
        }
    }

    // Auto-snap checkerboard interior corners off the main thread whenever handles settle
    LaunchedEffect(mode, frozenGray, dragCorners, checkerGrid, activeHandle) {
        val gray = frozenGray
        if (mode == LiveCalibMode.CHECKERBOARD && gray != null && activeHandle == -1) {
            delay(80)
            isSnapping = true
            try {
                val outerPx = dragCorners.map { Vec2(it.x * gray.width, it.y * gray.height) }
                snappedCorners = withContext(Dispatchers.Default) {
                    ImageFeatures.refineCheckerboardCorners(
                        img = gray,
                        outerCornersPx = outerPx,
                        cols = checkerGrid.cols,
                        rows = checkerGrid.rows,
                        squareSize = 1.0,
                        searchRadius = 10,
                        subPixRadius = 4
                    )
                }
            } finally {
                isSnapping = false
            }
        }
    }

    // Recompute Any-Plane calibration whenever views change (return results to Main before writing Compose state)
    LaunchedEffect(anyPlaneViews) {
        if (anyPlaneViews.size < 3) {
            anyPlaneZhang = null
            anyPlaneLm = null
        } else {
            val (z, lm) = withContext(Dispatchers.Default) {
                val solvedZ = CameraCalibration.solveZhangClosedForm(anyPlaneViews, captureW, captureH, zeroSkew = true)
                val solvedLm = if (solvedZ != null && !solvedZ.isDegenerate) {
                    CameraCalibration.refineLevenbergMarquardt(
                        views = anyPlaneViews,
                        initialIntrinsics = solvedZ.intrinsics,
                        initialPoses = solvedZ.poses,
                        refineDistortion = false,
                        maxIterations = 25
                    )
                } else null
                solvedZ to solvedLm
            }
            anyPlaneZhang = z
            anyPlaneLm = lm
        }
    }

    // Recompute Checkerboard calibration (with k1, k2!) whenever views change
    LaunchedEffect(checkerViews) {
        if (checkerViews.size < 3) {
            checkerZhang = null
            checkerLm = null
        } else {
            val (z, lm) = withContext(Dispatchers.Default) {
                val solvedZ = CameraCalibration.solveZhangClosedForm(checkerViews, captureW, captureH, zeroSkew = true)
                val solvedLm = if (solvedZ != null && !solvedZ.isDegenerate) {
                    CameraCalibration.refineLevenbergMarquardt(
                        views = checkerViews,
                        initialIntrinsics = solvedZ.intrinsics,
                        initialPoses = solvedZ.poses,
                        refineDistortion = true,
                        maxIterations = 30
                    )
                } else null
                solvedZ to solvedLm
            }
            checkerZhang = z
            checkerLm = lm
        }
    }

    // Recompute Pure-Rotation self-calibration whenever pairs change
    LaunchedEffect(rotPairs) {
        pureRotResult = if (rotPairs.isEmpty()) {
            null
        } else {
            withContext(Dispatchers.Default) {
                CameraCalibration.solvePureRotationFocal(
                    homographies = rotPairs.map { it.ransac.homography },
                    imageWidth = rotW,
                    imageHeight = rotH
                )
            }
        }
    }

    Column(
        modifier = Modifier
            .fillMaxSize()
            .verticalScroll(rememberScrollState())
            .padding(horizontal = 14.dp, vertical = 10.dp),
        verticalArrangement = Arrangement.spacedBy(10.dp)
    ) {
        // 3-Mode Selector Bar
        Row(
            modifier = Modifier
                .fillMaxWidth()
                .clip(RoundedCornerShape(10.dp))
                .background(LabColors.Surface)
                .border(1.dp, LabColors.Border, RoundedCornerShape(10.dp))
                .padding(3.dp),
            horizontalArrangement = Arrangement.spacedBy(4.dp)
        ) {
            LiveCalibMode.entries.forEach { m ->
                val sel = mode == m
                Box(
                    modifier = Modifier
                        .weight(1f)
                        .defaultMinSize(minHeight = 44.dp)
                        .clip(RoundedCornerShape(7.dp))
                        .background(if (sel) LabColors.Accent else Color.Transparent)
                        .selectable(
                            selected = sel,
                            role = Role.Tab,
                            onClick = {
                                mode = m
                                frozenBitmap = null
                                frozenGray = null
                                snappedCorners = null
                            }
                        )
                        .padding(vertical = 8.dp),
                    contentAlignment = Alignment.Center
                ) {
                    Text(
                        text = m.label,
                        color = if (sel) LabColors.Background else LabColors.TextSecondary,
                        fontSize = 11.5.sp,
                        fontWeight = FontWeight.SemiBold,
                        maxLines = 1,
                        overflow = TextOverflow.Ellipsis
                    )
                }
            }
        }

        if (!hasPermission) {
            CameraPermissionPromptCard(
                description = "Grant camera access to calibrate your phone three ways — Any Plane (book/A4), Guided Sub-Pixel Checkerboard, or Targetless Pure Rotation — and benchmark against factory Camera2 K.",
                permissionState = permissionState
            )
            return@Column
        }

        // Mode-specific sub-controls (aspect ratio or grid size)
        if (mode == LiveCalibMode.ANY_PLANE) {
            Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(6.dp)) {
                CalibPlaneAspect.entries.forEach { a ->
                    val sel = planeAspect == a
                    Box(
                        modifier = Modifier
                            .weight(1f)
                            .defaultMinSize(minHeight = 44.dp)
                            .clip(RoundedCornerShape(8.dp))
                            .background(if (sel) LabColors.Accent.copy(alpha = 0.2f) else LabColors.Surface)
                            .border(1.dp, if (sel) LabColors.Accent else LabColors.Border, RoundedCornerShape(8.dp))
                            .selectable(
                                selected = sel,
                                role = Role.Tab,
                                onClick = {
                                    if (planeAspect != a) {
                                        planeAspect = a
                                        anyPlaneViews = emptyList()
                                    }
                                }
                            )
                            .padding(vertical = 6.dp),
                        contentAlignment = Alignment.Center
                    ) {
                        Text(a.label, color = if (sel) LabColors.Accent else LabColors.TextSecondary, fontSize = 11.sp, fontWeight = FontWeight.SemiBold)
                    }
                }
            }
        } else if (mode == LiveCalibMode.CHECKERBOARD) {
            Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(6.dp)) {
                CheckerGridSize.entries.forEach { g ->
                    val sel = checkerGrid == g
                    Box(
                        modifier = Modifier
                            .weight(1f)
                            .defaultMinSize(minHeight = 44.dp)
                            .clip(RoundedCornerShape(8.dp))
                            .background(if (sel) LabColors.Accent.copy(alpha = 0.2f) else LabColors.Surface)
                            .border(1.dp, if (sel) LabColors.Accent else LabColors.Border, RoundedCornerShape(8.dp))
                            .selectable(
                                selected = sel,
                                role = Role.Tab,
                                onClick = {
                                    if (checkerGrid != g) {
                                        checkerGrid = g
                                        checkerViews = emptyList()
                                        snappedCorners = null
                                    }
                                }
                            )
                            .padding(vertical = 6.dp),
                        contentAlignment = Alignment.Center
                    ) {
                        Text(g.label, color = if (sel) LabColors.Accent else LabColors.TextSecondary, fontSize = 11.sp, fontWeight = FontWeight.SemiBold)
                    }
                }
            }
        }

        // =========================================================================
        // CAMERA VIEWPORT OR FROZEN CORNER-TAGGING VIEWPORT
        // =========================================================================
        if (shouldStreamCamera) {
            Box(
                modifier = Modifier
                    .fillMaxWidth()
                    .aspectRatio(3f / 4f)
                    .clip(RoundedCornerShape(16.dp))
                    .background(Color.Black)
                    .border(1.dp, LabColors.Border, RoundedCornerShape(16.dp))
            ) {
                AndroidView(
                    modifier = Modifier.fillMaxSize(),
                    factory = { ctx ->
                        TextureView(ctx).apply {
                            textureViewRef = this
                            surfaceTextureListener = object : TextureView.SurfaceTextureListener {
                                override fun onSurfaceTextureAvailable(surface: SurfaceTexture, w: Int, h: Int) {
                                    surfaceTexRef = surface
                                    setTransform(controller.profile.centerCropTransformMatrix(w, h))
                                    controller.start(surface)
                                }
                                override fun onSurfaceTextureSizeChanged(surface: SurfaceTexture, w: Int, h: Int) {
                                    setTransform(controller.profile.centerCropTransformMatrix(w, h))
                                }
                                override fun onSurfaceTextureDestroyed(surface: SurfaceTexture): Boolean {
                                    surfaceTexRef = null
                                    controller.stop()
                                    return true
                                }
                                override fun onSurfaceTextureUpdated(surface: SurfaceTexture) = Unit
                            }
                        }
                    }
                )

                val bannerText = when (mode) {
                    LiveCalibMode.ANY_PLANE -> "View ${anyPlaneViews.size + 1}: Tilt a ${planeAspect.label} at a NEW 3D angle & Freeze"
                    LiveCalibMode.CHECKERBOARD -> "View ${checkerViews.size + 1}: Aim at tilted checkerboard (screen/paper) & Freeze"
                    LiveCalibMode.PURE_ROTATION -> if (anchorGray == null) {
                        "Stand 2–5 m from textured scene → Lock Anchor Frame"
                    } else {
                        "Anchor locked (${anchorFeatures.size} corners) • Rotate 12°–25° in place & Capture Pair"
                    }
                }
                Text(
                    text = bannerText,
                    color = LabColors.TextPrimary,
                    fontSize = 11.sp,
                    modifier = Modifier
                        .align(Alignment.TopStart)
                        .padding(10.dp)
                        .background(LabColors.Background.copy(alpha = 0.82f), RoundedCornerShape(8.dp))
                        .padding(horizontal = 8.dp, vertical = 4.dp)
                )
            }

            if (mode == LiveCalibMode.PURE_ROTATION) {
                Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                    Button(
                        onClick = {
                            val tv = textureViewRef ?: return@Button
                            val bmp = tv.getBitmap(rotW, rotH) ?: return@Button
                            isProcessingRot = true
                            rotStatusMsg = "Detecting Shi-Tomasi corners..."
                            vm.activeJob?.cancel()
                            vm.activeJob = vm.viewModelScope.launch {
                                try {
                                    val (gray, feats) = withContext(Dispatchers.Default) {
                                        val px = IntArray(rotW * rotH)
                                        bmp.getPixels(px, 0, rotW, 0, 0, rotW, rotH)
                                        val g = GrayImage.fromArgbPixels(px, rotW, rotH)
                                        val f = ImageFeatures.detectShiTomasiCorners(g, maxCorners = 200, minDistance = 10)
                                        g to f
                                    }
                                    anchorGray = gray
                                    anchorFeatures = feats
                                    rotPairs = emptyList()
                                    latestPairPreviewBitmap = null
                                    rotStatusMsg = "Anchor locked with ${feats.size} Shi-Tomasi corners. Now rotate 12°–25° in place!"
                                } finally {
                                    bmp.recycle()
                                    isProcessingRot = false
                                }
                            }
                        },
                        enabled = isStreaming && !isProcessingRot,
                        modifier = Modifier.weight(1f),
                        shape = RoundedCornerShape(10.dp),
                        colors = ButtonDefaults.buttonColors(
                            containerColor = if (anchorGray == null) LabColors.Accent else LabColors.Surface,
                            contentColor = if (anchorGray == null) LabColors.Background else LabColors.Accent
                        )
                    ) {
                        Text(if (anchorGray == null) "Lock Anchor" else "Reset Anchor", fontSize = 12.sp, fontWeight = FontWeight.Bold)
                    }

                    Button(
                        onClick = {
                            val tv = textureViewRef ?: return@Button
                            val aGray = anchorGray ?: return@Button
                            val aFeats = anchorFeatures
                            val bmp = tv.getBitmap(rotW, rotH) ?: return@Button
                            isProcessingRot = true
                            rotStatusMsg = "Matching ZNCC patches & running RANSAC..."
                            vm.activeJob?.cancel()
                            vm.activeJob = vm.viewModelScope.launch {
                                try {
                                    val (ransac, matchCount) = withContext(Dispatchers.Default) {
                                        val px = IntArray(rotW * rotH)
                                        bmp.getPixels(px, 0, rotW, 0, 0, rotW, rotH)
                                        val gB = GrayImage.fromArgbPixels(px, rotW, rotH)
                                        val ptsB = ImageFeatures.detectShiTomasiCorners(gB, maxCorners = 200, minDistance = 10)
                                        val matches = ImageFeatures.matchFeaturesZncc(aGray, aFeats, gB, ptsB, maxDispPx = 110.0)
                                        val r = ImageFeatures.estimateHomographyRansac(matches, inlierThreshPx = 2.8)
                                        r to matches.size
                                    }
                                    if (ransac != null && ransac.inliers.size >= 12) {
                                        rotPairs = (rotPairs + PureRotPairRecord(ransac)).takeLast(MAX_ROT_PAIRS)
                                        latestPairPreviewBitmap = bmp.asImageBitmap()
                                        rotStatusMsg = "Pair #${rotPairs.size}: ${ransac.inliers.size}/$matchCount RANSAC inliers (RMS ${fmt("%.2f", ransac.rmsInlierErrorPx)} px)"
                                    } else {
                                        bmp.recycle()
                                        rotStatusMsg = "Only ${ransac?.inliers?.size ?: 0} inliers (from $matchCount matches). Rotate slightly less (12°–20°) with more scene texture."
                                    }
                                } finally {
                                    isProcessingRot = false
                                }
                            }
                        },
                        enabled = isStreaming && anchorGray != null && !isProcessingRot,
                        modifier = Modifier.weight(1.2f),
                        shape = RoundedCornerShape(10.dp),
                        colors = ButtonDefaults.buttonColors(containerColor = LabColors.Success, contentColor = LabColors.Background)
                    ) {
                        Text("Capture Rotated Pair", fontSize = 12.sp, fontWeight = FontWeight.Bold)
                    }
                }
            } else {
                // Freeze button for Any Plane / Checkerboard (grayscale conversion handled by LaunchedEffect(frozenBitmap, mode))
                Button(
                    onClick = {
                        val tv = textureViewRef ?: return@Button
                        val bmp = tv.getBitmap(captureW, captureH) ?: return@Button
                        frozenBitmap = bmp
                        snappedCorners = null
                        controller.stop()
                    },
                    enabled = isStreaming,
                    modifier = Modifier.fillMaxWidth(),
                    shape = RoundedCornerShape(12.dp),
                    colors = ButtonDefaults.buttonColors(containerColor = LabColors.Accent, contentColor = LabColors.Background)
                ) {
                    Text(
                        text = if (mode == LiveCalibMode.ANY_PLANE) {
                            "Freeze View #${anyPlaneViews.size + 1} (Tag 4 Corners)"
                        } else {
                            "Freeze View #${checkerViews.size + 1} (Guided Checkerboard Snap)"
                        },
                        fontSize = 13.sp,
                        fontWeight = FontWeight.Bold
                    )
                }
            }
        } else {
            // FROZEN FRAME CORNER TAGGING (Any Plane or Guided Checkerboard)
            val latestDragCorners by rememberUpdatedState(dragCorners)
            Box(
                modifier = Modifier
                    .fillMaxWidth()
                    .aspectRatio(3f / 4f)
                    .clip(RoundedCornerShape(16.dp))
                    .border(1.dp, LabColors.Border, RoundedCornerShape(16.dp))
                    .pointerInput(Unit) {
                        detectDragGestures(
                            onDragStart = { start ->
                                var best = -1
                                var bestD = 125f
                                latestDragCorners.forEachIndexed { idx, c ->
                                    val d = hypot((c.x * size.width).toFloat() - start.x, (c.y * size.height).toFloat() - start.y)
                                    if (d < bestD) { bestD = d; best = idx }
                                }
                                activeHandle = best
                            },
                            onDragEnd = { activeHandle = -1 },
                            onDragCancel = { activeHandle = -1 },
                            onDrag = { change, drag ->
                                val i = activeHandle
                                if (i in 0..3 && size.width > 0 && size.height > 0) {
                                    change.consume()
                                    val curList = latestDragCorners
                                    val cur = curList[i]
                                    val updated = curList.toMutableList()
                                    updated[i] = Vec2(
                                        (cur.x + drag.x / size.width).coerceIn(0.03, 0.97),
                                        (cur.y + drag.y / size.height).coerceIn(0.03, 0.97)
                                    )
                                    dragCorners = updated
                                }
                            }
                        )
                    }
            ) {
                frozenImageBitmap?.let { imgBmp ->
                    Image(
                        bitmap = imgBmp,
                        contentDescription = "Frozen calibration frame",
                        contentScale = ContentScale.FillBounds,
                        modifier = Modifier.fillMaxSize()
                    )
                }

                Canvas(modifier = Modifier.fillMaxSize()) {
                    val sx = size.width / captureW.toFloat()
                    val sy = size.height / captureH.toFloat()

                    // Outer quad lines
                    for (i in 0 until 4) {
                        val a = dragCorners[i]
                        val b = dragCorners[(i + 1) % 4]
                        drawLine(
                            color = LabColors.Accent,
                            start = Offset((a.x * size.width).toFloat(), (a.y * size.height).toFloat()),
                            end = Offset((b.x * size.width).toFloat(), (b.y * size.height).toFloat()),
                            strokeWidth = 2.6f
                        )
                    }

                    // In Guided Checkerboard mode, show predicted homography grid & sub-pixel snapped green crosshairs!
                    if (mode == LiveCalibMode.CHECKERBOARD) {
                        snappedCorners?.forEach { c ->
                            val po = Offset((c.predictedPx.x * sx).toFloat(), (c.predictedPx.y * sy).toFloat())
                            val ro = Offset((c.refinedPx.x * sx).toFloat(), (c.refinedPx.y * sy).toFloat())
                            drawCircle(LabColors.Accent.copy(alpha = 0.55f), radius = 3.5f, center = po)
                            drawLine(LabColors.Accel, po, ro, strokeWidth = 1.8f)
                            drawCircle(LabColors.Success, radius = 5.5f, center = ro, style = Stroke(2.2f))
                        }
                    }

                    // 4 Draggable Outer Handles
                    dragCorners.forEachIndexed { idx, c ->
                        val o = Offset((c.x * size.width).toFloat(), (c.y * size.height).toFloat())
                        val dragging = idx == activeHandle
                        drawCircle(if (dragging) LabColors.Accent else LabColors.Accel, radius = if (dragging) 22f else 15f, center = o, style = Stroke(3.5f))
                        drawCircle(LabColors.Background.copy(alpha = 0.7f), radius = 5f, center = o)
                    }
                }

                Text(
                    text = if (mode == LiveCalibMode.ANY_PLANE) {
                        "Drag 4 yellow handles to the ${planeAspect.label} corners"
                    } else if (isSnapping) {
                        "Snapping ${checkerGrid.cols * checkerGrid.rows} sub-pixel saddle corners..."
                    } else {
                        "Align 4 handles to outermost INNER corners • Green = snapped sub-px"
                    },
                    color = LabColors.TextPrimary,
                    fontSize = 10.5.sp,
                    modifier = Modifier
                        .align(Alignment.TopStart)
                        .padding(10.dp)
                        .background(LabColors.Background.copy(alpha = 0.82f), RoundedCornerShape(8.dp))
                        .padding(horizontal = 8.dp, vertical = 4.dp)
                )
            }

            Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                OutlinedButton(
                    onClick = {
                        frozenBitmap = null
                        frozenGray = null
                        snappedCorners = null
                    },
                    modifier = Modifier.weight(1f),
                    shape = RoundedCornerShape(10.dp)
                ) {
                    Text("Retake", fontSize = 12.sp, color = LabColors.TextSecondary)
                }
                Button(
                    onClick = {
                        if (mode == LiveCalibMode.ANY_PLANE) {
                            val hw = planeAspect.w * 0.5
                            val hh = planeAspect.h * 0.5
                            val planePts = listOf(Vec2(-hw, -hh), Vec2(hw, -hh), Vec2(hw, hh), Vec2(-hw, hh))
                            val imgPts = dragCorners.map { Vec2(it.x * captureW, it.y * captureH) }
                            anyPlaneViews = (anyPlaneViews + PlanarCalibrationView(planePts, imgPts)).takeLast(MAX_CALIB_VIEWS)
                        } else {
                            val snapped = snappedCorners
                            if (snapped != null && snapped.size == checkerGrid.cols * checkerGrid.rows) {
                                checkerViews = (checkerViews + PlanarCalibrationView(
                                    planePoints = snapped.map { it.gridCoord },
                                    imagePoints = snapped.map { it.refinedPx }
                                )).takeLast(MAX_CALIB_VIEWS)
                            }
                        }
                        frozenBitmap = null
                        frozenGray = null
                        snappedCorners = null
                    },
                    enabled = mode == LiveCalibMode.ANY_PLANE || (snappedCorners != null && !isSnapping),
                    modifier = Modifier.weight(1.5f),
                    shape = RoundedCornerShape(10.dp),
                    colors = ButtonDefaults.buttonColors(containerColor = LabColors.Success, contentColor = LabColors.Background)
                ) {
                    Text(
                        text = if (mode == LiveCalibMode.ANY_PLANE) "+ Add Plane View" else "+ Add ${checkerGrid.cols * checkerGrid.rows} Snapped Pts",
                        fontSize = 12.sp,
                        fontWeight = FontWeight.Bold
                    )
                }
            }
        }

        // =========================================================================
        // MODE-SPECIFIC RESULTS & FACTORY COMPARISON CARD
        // =========================================================================
        when (mode) {
            LiveCalibMode.ANY_PLANE -> {
                LiveZhangResultCard(
                    title = "Any-Plane Zhang Calibration (${anyPlaneViews.size}/3+ views)",
                    viewCount = anyPlaneViews.size,
                    zhang = anyPlaneZhang,
                    lm = anyPlaneLm,
                    factoryK = factoryK600,
                    factoryDist = factoryDistDisplay,
                    showDistortion = false,
                    onClear = { anyPlaneViews = emptyList() }
                )
            }

            LiveCalibMode.CHECKERBOARD -> {
                LiveZhangResultCard(
                    title = "Guided Checkerboard Zhang + Schur-LM (${checkerViews.size}/3+ views)",
                    viewCount = checkerViews.size,
                    zhang = checkerZhang,
                    lm = checkerLm,
                    factoryK = factoryK600,
                    factoryDist = factoryDistDisplay,
                    showDistortion = true,
                    onClear = { checkerViews = emptyList() }
                )
            }

            LiveCalibMode.PURE_ROTATION -> {
                // Show latest matched feature flow overlay if available
                val latestPair = rotPairs.lastOrNull()
                val latestPreview = latestPairPreviewBitmap
                if (latestPair != null && latestPreview != null) {
                    Box(
                        modifier = Modifier
                            .fillMaxWidth(0.72f)
                            .align(Alignment.CenterHorizontally)
                            .aspectRatio(3f / 4f)
                            .clip(RoundedCornerShape(14.dp))
                            .border(1.dp, LabColors.Success.copy(alpha = 0.6f), RoundedCornerShape(14.dp))
                    ) {
                        Image(
                            bitmap = latestPreview,
                            contentDescription = "RANSAC inlier feature tracks",
                            contentScale = ContentScale.FillBounds,
                            modifier = Modifier.fillMaxSize()
                        )
                        Canvas(modifier = Modifier.fillMaxSize()) {
                            val sx = size.width / rotW.toFloat()
                            val sy = size.height / rotH.toFloat()
                            latestPair.ransac.inliers.forEach { (pA, pB) ->
                                val a = Offset((pA.x * sx).toFloat(), (pA.y * sy).toFloat())
                                val b = Offset((pB.x * sx).toFloat(), (pB.y * sy).toFloat())
                                drawLine(LabColors.Success, a, b, strokeWidth = 2.0f)
                                drawCircle(LabColors.Accel, radius = 3.2f, center = b)
                            }
                        }
                        Text(
                            text = "Latest Pair: ${latestPair.ransac.inliers.size}/${latestPair.ransac.totalMatches} RANSAC inliers",
                            color = LabColors.Success,
                            fontSize = 10.5.sp,
                            fontWeight = FontWeight.Bold,
                            modifier = Modifier
                                .align(Alignment.TopStart)
                                .padding(8.dp)
                                .background(LabColors.Background.copy(alpha = 0.82f), RoundedCornerShape(6.dp))
                                .padding(horizontal = 6.dp, vertical = 3.dp)
                        )
                    }
                }

                Column(
                    modifier = Modifier
                        .fillMaxWidth()
                        .background(LabColors.Surface, RoundedCornerShape(14.dp))
                        .border(1.dp, LabColors.Border, RoundedCornerShape(14.dp))
                        .padding(14.dp),
                    verticalArrangement = Arrangement.spacedBy(8.dp)
                ) {
                    Text("Pure-Rotation Self-Calibration (Hω*Hᵀ = ω*)", color = LabColors.Accent, fontSize = 12.5.sp, fontWeight = FontWeight.Bold)
                    rotStatusMsg?.let { msg ->
                        Text(msg, color = LabColors.TextSecondary, fontSize = 11.sp)
                    }

                    val pr = pureRotResult
                    if (pr != null) {
                        val estF600 = pr.focalLengthPx * 2.0 // scale 300x400 -> 600x800 display coords
                        val facF = 0.5 * (factoryK600.fx + factoryK600.fy)
                        val pctErr = abs(estF600 - facF) / max(facF, 1.0) * 100.0
                        val estHfov = pr.intrinsics.hfovDeg()
                        val facHfov = factoryK300.hfovDeg()

                        ComparisonHeaderRow("Metric", "Self-Calib", "Factory K", "Delta")
                        ComparisonValueRow("f (600px)", fmt("%.1f", estF600), fmt("%.1f", facF), "${fmt("%.1f", pctErr)}%", highlightLast = true)
                        ComparisonValueRow("HFOV", "${fmt("%.1f", estHfov)}°", "${fmt("%.1f", facHfov)}°", "${fmt("%+.1f", estHfov - facHfov)}°")
                        ComparisonValueRow("Pairs", "${pr.pairCount}", "—", "res=${fmt("%.3f", pr.meanAlgebraicResidual)}")

                        Text(
                            text = "Recovered SO(3) rotations: " + pr.rotationAnglesDeg.mapIndexed { i, deg ->
                                "θ${i + 1}=${fmt("%.1f", deg)}°"
                            }.joinToString("  •  "),
                            color = LabColors.Gyro,
                            fontSize = 11.sp,
                            fontFamily = FontFamily.Monospace
                        )
                    } else {
                        Text(
                            text = "Lock an Anchor frame, rotate your phone 12°–25° in place without walking, and tap Capture Rotated Pair to estimate focal length f with zero targets.",
                            color = LabColors.TextSecondary,
                            fontSize = 11.5.sp
                        )
                    }

                    if (rotPairs.isNotEmpty() || anchorGray != null) {
                        OutlinedButton(
                            onClick = {
                                anchorGray = null
                                anchorFeatures = emptyList()
                                rotPairs = emptyList()
                                latestPairPreviewBitmap = null
                                pureRotResult = null
                                rotStatusMsg = null
                            },
                            modifier = Modifier.fillMaxWidth(),
                            shape = RoundedCornerShape(10.dp)
                        ) {
                            Text("Clear Pure-Rotation Session", fontSize = 12.sp, color = LabColors.TextSecondary)
                        }
                    }
                }
            }
        }
        Spacer(modifier = Modifier.height(14.dp))
    }
}

@Composable
private fun LiveZhangResultCard(
    title: String,
    viewCount: Int,
    zhang: ZhangClosedFormResult?,
    lm: CalibrationLmResult?,
    factoryK: CameraIntrinsics,
    factoryDist: DistortionCoeffs,
    showDistortion: Boolean,
    onClear: () -> Unit
) {
    Column(
        modifier = Modifier
            .fillMaxWidth()
            .background(LabColors.Surface, RoundedCornerShape(14.dp))
            .border(1.dp, LabColors.Border, RoundedCornerShape(14.dp))
            .padding(14.dp),
        verticalArrangement = Arrangement.spacedBy(8.dp)
    ) {
        Text(title, color = LabColors.Accent, fontSize = 12.5.sp, fontWeight = FontWeight.Bold)

        if (viewCount < 3) {
            Text(
                text = "Captured $viewCount view(s). Capture ${3 - viewCount} more view(s) at distinct 3D tilt angles (yaw/pitch) to solve ω = K⁻ᵀK⁻¹.",
                color = LabColors.TextSecondary,
                fontSize = 11.5.sp
            )
        } else if (zhang == null) {
            Text(
                text = "Current views did not yield a positive-definite ω — make sure the plane tilts in distinct directions (not parallel) and corners are ordered TL → TR → BR → BL.",
                color = LabColors.DangerText,
                fontSize = 11.5.sp
            )
        } else {
            val estK = lm?.intrinsics ?: zhang.intrinsics
            val estDist = lm?.distortion ?: DistortionCoeffs.ZERO
            val statusTextColor = if (zhang.isDegenerate) LabColors.DangerText else LabColors.Success
            val statusBgColor = if (zhang.isDegenerate) LabColors.Danger else LabColors.Success
            Text(
                text = if (zhang.isDegenerate) {
                    "Warning: High κ(V) = ${fmt("%.0f", zhang.iacConditionNumber)} — add a steeper tilted view!"
                } else {
                    "Solved! κ(V) = ${fmt("%.1f", zhang.iacConditionNumber)} • RMS ${fmt("%.2f", zhang.rmsReprojectionPx)} → ${fmt("%.2f", lm?.finalRmsPx ?: zhang.rmsReprojectionPx)} px"
                },
                color = statusTextColor,
                fontSize = 11.sp,
                fontWeight = FontWeight.Bold,
                modifier = Modifier
                    .fillMaxWidth()
                    .background(statusBgColor.copy(alpha = 0.12f), RoundedCornerShape(8.dp))
                    .padding(horizontal = 8.dp, vertical = 5.dp)
            )

            ComparisonHeaderRow("Param", "Calibrated", "Factory K", "Diff")
            ComparisonValueRow("fx (px)", fmt("%.1f", estK.fx), fmt("%.1f", factoryK.fx), "${fmt("%+.1f", (estK.fx - factoryK.fx) / factoryK.fx * 100.0)}%", highlightLast = true)
            ComparisonValueRow("fy (px)", fmt("%.1f", estK.fy), fmt("%.1f", factoryK.fy), "${fmt("%+.1f", (estK.fy - factoryK.fy) / factoryK.fy * 100.0)}%")
            ComparisonValueRow("cx (px)", fmt("%.1f", estK.cx), fmt("%.1f", factoryK.cx), fmt("%+.1f", estK.cx - factoryK.cx))
            ComparisonValueRow("cy (px)", fmt("%.1f", estK.cy), fmt("%.1f", factoryK.cy), fmt("%+.1f", estK.cy - factoryK.cy))
            ComparisonValueRow("HFOV", "${fmt("%.1f", estK.hfovDeg())}°", "${fmt("%.1f", factoryK.hfovDeg())}°", "${fmt("%+.1f", estK.hfovDeg() - factoryK.hfovDeg())}°")
            if (showDistortion) {
                ComparisonValueRow("k₁", fmt("%.3f", estDist.k1), fmt("%.3f", factoryDist.k1), fmt("%+.3f", estDist.k1 - factoryDist.k1))
                ComparisonValueRow("k₂", fmt("%.3f", estDist.k2), fmt("%.3f", factoryDist.k2), fmt("%+.3f", estDist.k2 - factoryDist.k2))
            }
        }

        if (viewCount > 0) {
            OutlinedButton(onClick = onClear, modifier = Modifier.fillMaxWidth(), shape = RoundedCornerShape(10.dp)) {
                Text("Clear Captured Views ($viewCount)", fontSize = 12.sp, color = LabColors.TextSecondary)
            }
        }
    }
}

@Composable
private fun ComparisonHeaderRow(c0: String, c1: String, c2: String, c3: String) {
    Row(
        modifier = Modifier
            .fillMaxWidth()
            .background(LabColors.Background, RoundedCornerShape(6.dp))
            .padding(horizontal = 8.dp, vertical = 5.dp),
        horizontalArrangement = Arrangement.SpaceBetween
    ) {
        Text(c0, color = LabColors.TextSecondary, fontSize = 10.5.sp, fontWeight = FontWeight.Bold, maxLines = 1, overflow = TextOverflow.Ellipsis, modifier = Modifier.weight(1.0f))
        Text(c1, color = LabColors.Accent, fontSize = 10.5.sp, fontWeight = FontWeight.Bold, maxLines = 1, overflow = TextOverflow.Ellipsis, modifier = Modifier.weight(1.0f))
        Text(c2, color = LabColors.Accel, fontSize = 10.5.sp, fontWeight = FontWeight.Bold, maxLines = 1, overflow = TextOverflow.Ellipsis, modifier = Modifier.weight(1.0f))
        Text(c3, color = LabColors.Success, fontSize = 10.5.sp, fontWeight = FontWeight.Bold, maxLines = 1, overflow = TextOverflow.Ellipsis, modifier = Modifier.weight(1.0f))
    }
}

@Composable
private fun ComparisonValueRow(c0: String, c1: String, c2: String, c3: String, highlightLast: Boolean = false) {
    Row(
        modifier = Modifier
            .fillMaxWidth()
            .padding(horizontal = 8.dp, vertical = 2.dp),
        horizontalArrangement = Arrangement.SpaceBetween
    ) {
        Text(c0, color = LabColors.TextSecondary, fontSize = 11.sp, fontFamily = FontFamily.Monospace, maxLines = 1, overflow = TextOverflow.Ellipsis, modifier = Modifier.weight(1.0f))
        Text(c1, color = LabColors.TextPrimary, fontSize = 11.sp, fontFamily = FontFamily.Monospace, maxLines = 1, overflow = TextOverflow.Ellipsis, modifier = Modifier.weight(1.0f))
        Text(c2, color = LabColors.TextPrimary, fontSize = 11.sp, fontFamily = FontFamily.Monospace, maxLines = 1, overflow = TextOverflow.Ellipsis, modifier = Modifier.weight(1.0f))
        Text(
            text = c3,
            color = if (highlightLast) LabColors.Success else LabColors.TextPrimary,
            fontSize = 11.sp,
            fontFamily = FontFamily.Monospace,
            fontWeight = if (highlightLast) FontWeight.Bold else FontWeight.Normal,
            maxLines = 1,
            overflow = TextOverflow.Ellipsis,
            modifier = Modifier.weight(1.0f)
        )
    }
}

@Composable
private fun LabeledSlider8(
    label: String,
    valueLabel: String,
    value: Float,
    range: ClosedFloatingPointRange<Float>,
    color: Color,
    onValueChange: (Float) -> Unit
) {
    Column {
        Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.SpaceBetween) {
            Text(label, color = LabColors.TextSecondary, fontSize = 11.sp)
            Text(valueLabel, color = color, fontSize = 11.sp, fontFamily = FontFamily.Monospace, fontWeight = FontWeight.Bold)
        }
        Slider(
            value = value,
            onValueChange = onValueChange,
            valueRange = range,
            colors = SliderDefaults.colors(thumbColor = color, activeTrackColor = color)
        )
    }
}
