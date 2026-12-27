package com.robotics.textbook.ui.chapters

import android.Manifest
import android.content.pm.PackageManager
import android.graphics.SurfaceTexture
import android.os.SystemClock
import android.view.TextureView
import androidx.activity.compose.rememberLauncherForActivityResult
import androidx.activity.result.contract.ActivityResultContracts
import androidx.compose.foundation.Canvas
import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.clickable
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.aspectRatio
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.Button
import androidx.compose.material3.ButtonDefaults
import androidx.compose.material3.Icon
import androidx.compose.material3.IconButton
import androidx.compose.material3.LinearProgressIndicator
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
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.rememberCoroutineScope
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.Path
import androidx.compose.ui.graphics.drawscope.Stroke
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import androidx.compose.ui.viewinterop.AndroidView
import androidx.core.content.ContextCompat
import androidx.lifecycle.Lifecycle
import androidx.lifecycle.LifecycleEventObserver
import androidx.lifecycle.compose.LocalLifecycleOwner
import com.robotics.textbook.camera.Camera2Controller
import com.robotics.textbook.gl.GlSceneRenderer
import com.robotics.textbook.gl.ScenePointCloud
import com.robotics.textbook.gl.SceneState
import com.robotics.textbook.gl.SceneTrail
import com.robotics.textbook.gl.SceneVector
import com.robotics.textbook.gl.Viewport3D
import com.robotics.textbook.math.CameraIntrinsics
import com.robotics.textbook.math.EpipolarGeometry
import com.robotics.textbook.math.GrayImage
import com.robotics.textbook.math.ImageFeatures
import com.robotics.textbook.math.ImuPreintegration
import com.robotics.textbook.math.ImuPreintegrator
import com.robotics.textbook.math.PnPResult
import com.robotics.textbook.math.SE3
import com.robotics.textbook.math.SO3
import com.robotics.textbook.math.SimulatedVioTrajectory
import com.robotics.textbook.math.Vec2
import com.robotics.textbook.math.Vec3
import com.robotics.textbook.math.VioScaleInitResult
import com.robotics.textbook.math.VisualInertial
import com.robotics.textbook.sensors.ImuSensorChannel
import com.robotics.textbook.sensors.ImuSensorHub
import com.robotics.textbook.ui.components.ChapterLabShell
import com.robotics.textbook.ui.components.LatexFormulaCard
import com.robotics.textbook.ui.components.ViewportOverlayContainer
import com.robotics.textbook.ui.theme.LabColors
import com.robotics.textbook.ui.theme.LabIcons
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.Job
import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.distinctUntilChanged
import kotlinx.coroutines.flow.map
import kotlinx.coroutines.launch
import kotlinx.coroutines.withContext
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.max

private enum class Chapter10Tab(val label: String) {
    READ("Read"),
    SANDBOX("PnP & VIO Sim"),
    LIVE_VIO("Live Camera+IMU")
}

private enum class Sandbox10Mode(val label: String) {
    PNP_SE3("SE(3) Huber PnP"),
    VIO_SCALE("VIO Scale Sim")
}

private data class PnPSandboxResult(
    val truePoseCW: SE3,
    val l2: PnPResult,
    val huber: PnPResult,
    val l2RotErrDeg: Double,
    val l2TransErrM: Double,
    val huberRotErrDeg: Double,
    val huberTransErrM: Double,
    val landmarks: List<Vec3>
)

private data class VioSimSolved(
    val sim: SimulatedVioTrajectory,
    val result: VioScaleInitResult?,
    val jacobianPosErrMm: Double
)

private data class LiveVioCaptureResult(
    val inliers02: Int,
    val sharedPnPCount: Int,
    val usedPnPForKf1: Boolean,
    val pnpRmsPx: Double,
    val visRotDeg: Double,
    val imuRotDeg: Double,
    val handEyeConsistencyDeg: Double,
    val pre01: ImuPreintegration,
    val pre12: ImuPreintegration,
    val scaleResult: VioScaleInitResult?,
    val baselineMeters: Double,
    val medianDepthMeters: Double,
    val metricCloudWorld: List<Vec3>,
    val cameraPosesWorld: List<SE3>
)

@Composable
fun Chapter10Screen(onBack: () -> Unit) {
    val context = LocalContext.current
    var activeTab by remember { mutableStateOf(Chapter10Tab.READ) }
    var sandboxMode by remember { mutableStateOf(Sandbox10Mode.PNP_SE3) }

    val sandboxRenderer = remember { GlSceneRenderer().apply { pointSizePx = 16f } }
    val liveRenderer = remember { GlSceneRenderer().apply { pointSizePx = 16f } }

    // Sandbox PnP controls
    var outlierPct by remember { mutableFloatStateOf(25f) }
    var pnpNoisePx by remember { mutableFloatStateOf(0.4f) }
    var initPerturbDeg by remember { mutableFloatStateOf(20f) }
    var huberDelta by remember { mutableFloatStateOf(2.5f) }

    // Sandbox VIO controls
    var trueScaleM by remember { mutableFloatStateOf(1.50f) }
    var accelExcitation by remember { mutableFloatStateOf(2.4f) }
    var biasShiftMps2 by remember { mutableFloatStateOf(0.10f) }

    val cameraController = remember { Camera2Controller(context) }
    var hasCameraPerm by remember {
        mutableStateOf(
            ContextCompat.checkSelfPermission(context, Manifest.permission.CAMERA) ==
                PackageManager.PERMISSION_GRANTED
        )
    }
    val permissionLauncher = rememberLauncherForActivityResult(
        contract = ActivityResultContracts.RequestPermission()
    ) { granted -> hasCameraPerm = granted }

    val subtitle = when (activeTab) {
        Chapter10Tab.READ -> "Capstone • SE(3) PnP, Forster Preintegration & Metric Scale"
        Chapter10Tab.SANDBOX -> "Huber IRLS vs L2 on SE(3) • Constant-Velocity Observability"
        Chapter10Tab.LIVE_VIO -> "Real Camera2 + 200 Hz IMU • Measure Sidestep in Centimeters"
    }

    ChapterLabShell(
        title = "Ch 10: Visual-Inertial & SE(3)",
        subtitle = subtitle,
        onBack = onBack,
        tabLabels = Chapter10Tab.entries.map { it.label },
        selectedTabIndex = activeTab.ordinal,
        onSelectTab = { activeTab = Chapter10Tab.entries[it] },
        chapter = CHAPTER_10_TEXTBOOK,
        onOpenLab = { key ->
            when (key) {
                "sandbox" -> activeTab = Chapter10Tab.SANDBOX
                "live_vio" -> activeTab = Chapter10Tab.LIVE_VIO
            }
        },
        isReadTab = activeTab == Chapter10Tab.READ,
        topBarActions = {
            if (activeTab == Chapter10Tab.SANDBOX) {
                IconButton(onClick = {
                    outlierPct = 25f; pnpNoisePx = 0.4f; initPerturbDeg = 20f; huberDelta = 2.5f
                    trueScaleM = 1.50f; accelExcitation = 2.4f; biasShiftMps2 = 0.10f
                }) {
                    Icon(LabIcons.RestartAlt, contentDescription = "Reset Sandbox")
                }
            }
        }
    ) {
        when (activeTab) {
            Chapter10Tab.SANDBOX -> VioAndPnPSandbox(
                renderer = sandboxRenderer,
                mode = sandboxMode,
                onModeChange = { sandboxMode = it },
                outlierPct = outlierPct,
                pnpNoisePx = pnpNoisePx,
                initPerturbDeg = initPerturbDeg,
                huberDelta = huberDelta,
                onOutlierChange = { outlierPct = it },
                onPnpNoiseChange = { pnpNoisePx = it },
                onPerturbChange = { initPerturbDeg = it },
                onHuberDeltaChange = { huberDelta = it },
                trueScaleM = trueScaleM,
                accelExcitation = accelExcitation,
                biasShiftMps2 = biasShiftMps2,
                onTrueScaleChange = { trueScaleM = it },
                onAccelExcitationChange = { accelExcitation = it },
                onBiasShiftChange = { biasShiftMps2 = it }
            )

            Chapter10Tab.LIVE_VIO -> LiveCameraImuVioLab(
                renderer = liveRenderer,
                controller = cameraController,
                hasPermission = hasCameraPerm,
                onRequestPermission = { permissionLauncher.launch(Manifest.permission.CAMERA) }
            )

            Chapter10Tab.READ -> Unit
        }
    }
}

// =================================================================================================
// TAB 2: SE(3) HUBER PnP & VIO METRIC SCALE SANDBOX
// =================================================================================================

@Composable
private fun VioAndPnPSandbox(
    renderer: GlSceneRenderer,
    mode: Sandbox10Mode,
    onModeChange: (Sandbox10Mode) -> Unit,
    outlierPct: Float,
    pnpNoisePx: Float,
    initPerturbDeg: Float,
    huberDelta: Float,
    onOutlierChange: (Float) -> Unit,
    onPnpNoiseChange: (Float) -> Unit,
    onPerturbChange: (Float) -> Unit,
    onHuberDeltaChange: (Float) -> Unit,
    trueScaleM: Float,
    accelExcitation: Float,
    biasShiftMps2: Float,
    onTrueScaleChange: (Float) -> Unit,
    onAccelExcitationChange: (Float) -> Unit,
    onBiasShiftChange: (Float) -> Unit
) {
    val virtK = remember { CameraIntrinsics(fx = 480.0, fy = 480.0, cx = 240.0, cy = 180.0, width = 480, height = 360) }
    val landmarks = remember { EpipolarGeometry.generateMultiDepthScene() }

    var pnpSolved by remember { mutableStateOf<PnPSandboxResult?>(null) }
    var vioSolved by remember { mutableStateOf<VioSimSolved?>(null) }

    // Solve SE(3) PnP (L2 vs Huber) off main thread
    LaunchedEffect(mode, outlierPct, pnpNoisePx, initPerturbDeg, huberDelta) {
        if (mode != Sandbox10Mode.PNP_SE3) return@LaunchedEffect
        pnpSolved = withContext(Dispatchers.Default) {
            val truePose = SE3(SO3.exp(Vec3(0.10, -0.22, 0.06)), Vec3(0.32, -0.15, 0.35))
            val angRad = initPerturbDeg * PI / 180.0
            val initPose = SE3(
                truePose.rotation * SO3.exp(Vec3(angRad * 0.55, -angRad * 0.70, angRad * 0.45)),
                truePose.translation + Vec3(-0.35, 0.28, 0.45)
            )
            val rng = java.util.Random(777L)
            val obs = landmarks.mapNotNull { pw ->
                val uv = virtK.projectWorld(pw, truePose) ?: return@mapNotNull null
                pw to Vec2(uv.x + rng.nextGaussian() * pnpNoisePx, uv.y + rng.nextGaussian() * pnpNoisePx)
            }.toMutableList()

            val nOut = ((obs.size * outlierPct) / 100f).toInt().coerceIn(0, obs.size / 2)
            for (i in 0 until nOut) {
                val idx = (i * 3) % obs.size
                val (pw, uv) = obs[idx]
                val sgn = if (i % 2 == 0) 1.0 else -1.0
                obs[idx] = pw to Vec2(uv.x + sgn * 65.0, uv.y - sgn * 52.0)
            }
            val pts3d = obs.map { it.first }
            val pts2d = obs.map { it.second }

            val l2 = VisualInertial.solvePnPSe3(pts3d, pts2d, virtK, initPose, huberDeltaPx = 0.0)
            val hub = VisualInertial.solvePnPSe3(pts3d, pts2d, virtK, initPose, huberDeltaPx = huberDelta.toDouble())

            PnPSandboxResult(
                truePoseCW = truePose,
                l2 = l2,
                huber = hub,
                l2RotErrDeg = (l2.poseCW.rotation.inverse() * truePose.rotation).log().norm() * 180.0 / PI,
                l2TransErrM = (l2.poseCW.translation - truePose.translation).norm(),
                huberRotErrDeg = (hub.poseCW.rotation.inverse() * truePose.rotation).log().norm() * 180.0 / PI,
                huberTransErrM = (hub.poseCW.translation - truePose.translation).norm(),
                landmarks = pts3d
            )
        }
    }

    // Solve VIO Metric Scale + Forster Bias Jacobian test off main thread
    LaunchedEffect(mode, trueScaleM, accelExcitation, biasShiftMps2) {
        if (mode != Sandbox10Mode.VIO_SCALE) return@LaunchedEffect
        vioSolved = withContext(Dispatchers.Default) {
            val sim = VisualInertial.simulateVioTrajectory(
                trueScaleMeters = trueScaleM.toDouble(),
                excitationAccel = accelExcitation.toDouble()
            )
            val res = VisualInertial.solveMetricScaleAndGravity(
                bodyRotationsWorld = sim.bodyRotations,
                unitlessPositionsWorld = sim.unitlessPositions,
                preintegrations = sim.preintegrations,
                knownGravityWorld = null
            )
            // Verify Forster O(1) first-order accel bias Jacobian against exact reintegration
            val dBa = Vec3(biasShiftMps2.toDouble(), -biasShiftMps2 * 0.6, biasShiftMps2 * 0.4)
            val pre0 = sim.preintegrations.first()
            val (_, _, pApprox) = pre0.correctedForBiasDelta(Vec3.ZERO, dBa)
            val simShifted = VisualInertial.simulateVioTrajectory(
                trueScaleMeters = trueScaleM.toDouble(),
                excitationAccel = accelExcitation.toDouble(),
                accelBias = -dBa
            )
            val pExact = simShifted.preintegrations.first().deltaP
            val errMm = (pApprox - pExact).norm() * 1000.0
            VioSimSolved(sim, res, errMm)
        }
    }

    // Build OpenGL 3D SceneState for active Sandbox mode
    val glScene = remember(mode, pnpSolved, vioSolved) {
        if (mode == Sandbox10Mode.PNP_SE3) {
            val ps = pnpSolved ?: return@remember SceneState()
            buildPnPGlScene(virtK, ps)
        } else {
            val vs = vioSolved ?: return@remember SceneState()
            buildVioTrajectoryGlScene(vs)
        }
    }

    Column(
        modifier = Modifier
            .fillMaxSize()
            .padding(horizontal = 14.dp, vertical = 10.dp),
        verticalArrangement = Arrangement.spacedBy(10.dp)
    ) {
        // Sub-mode Toggle (pinned)
        Row(
            modifier = Modifier
                .fillMaxWidth()
                .clip(RoundedCornerShape(10.dp))
                .background(LabColors.Surface)
                .border(1.dp, LabColors.Border, RoundedCornerShape(10.dp))
                .padding(3.dp),
            horizontalArrangement = Arrangement.spacedBy(4.dp)
        ) {
            Sandbox10Mode.entries.forEach { m ->
                val sel = mode == m
                Box(
                    modifier = Modifier
                        .weight(1f)
                        .clip(RoundedCornerShape(7.dp))
                        .background(if (sel) LabColors.Accent else Color.Transparent)
                        .clickable { onModeChange(m) }
                        .padding(vertical = 8.dp),
                    contentAlignment = Alignment.Center
                ) {
                    Text(m.label, color = if (sel) LabColors.Background else LabColors.TextSecondary, fontSize = 12.sp, fontWeight = FontWeight.SemiBold)
                }
            }
        }

        // OpenGL 3D Viewport pinned outside verticalScroll to prevent SurfaceView clipping & gesture conflicts
        ViewportOverlayContainer(height = 250.dp) {
            Viewport3D(renderer = renderer, sceneState = glScene, modifier = Modifier.fillMaxSize())
            Row(
                modifier = Modifier
                    .align(Alignment.BottomStart)
                    .padding(8.dp)
                    .background(LabColors.Background.copy(alpha = 0.82f), RoundedCornerShape(8.dp))
                    .padding(horizontal = 8.dp, vertical = 4.dp),
                horizontalArrangement = Arrangement.spacedBy(8.dp)
            ) {
                if (mode == Sandbox10Mode.PNP_SE3) {
                    Text("□ Truth", color = LabColors.Accent, fontSize = 10.sp, fontWeight = FontWeight.Bold)
                    Text("□ Huber", color = LabColors.Success, fontSize = 10.sp, fontWeight = FontWeight.Bold)
                    Text("□ L2", color = LabColors.Danger, fontSize = 10.sp, fontWeight = FontWeight.Bold)
                } else {
                    Text("─ True Path", color = LabColors.Accent, fontSize = 10.sp, fontWeight = FontWeight.Bold)
                    Text("─ VIO Metric", color = LabColors.Success, fontSize = 10.sp, fontWeight = FontWeight.Bold)
                    Text("↓ g_W", color = LabColors.Danger, fontSize = 10.sp, fontWeight = FontWeight.Bold)
                }
            }
        }

        Column(
            modifier = Modifier
                .weight(1f)
                .verticalScroll(rememberScrollState()),
            verticalArrangement = Arrangement.spacedBy(10.dp)
        ) {

        if (mode == Sandbox10Mode.PNP_SE3) {
            LatexFormulaCard(
                latex = """T_{CW} \leftarrow \exp([\delta\boldsymbol{\xi}]_\wedge)\,T_{CW}, \qquad \left(\sum w_i J_i^\top J_i + \mu D\right)\delta\boldsymbol{\xi} = -\sum w_i J_i^\top \mathbf{r}_i""",
                accentHex = "#38BDF8"
            )

            pnpSolved?.let { ps ->
                Column(
                    modifier = Modifier
                        .fillMaxWidth()
                        .background(LabColors.Surface, RoundedCornerShape(14.dp))
                        .border(1.dp, LabColors.Border, RoundedCornerShape(14.dp))
                        .padding(14.dp),
                    verticalArrangement = Arrangement.spacedBy(8.dp)
                ) {
                    Text("SE(3) PnP Accuracy: Ordinary L2 vs. Huber Robust IRLS", color = LabColors.Accent, fontSize = 12.sp, fontWeight = FontWeight.Bold)
                    Row10Table("Solver", "Rot Err", "Trans Err", "Inliers", isHeader = true)
                    Row10Table("L2 Gauss–Newton", "${"%.2f".format(ps.l2RotErrDeg)}°", "${"%.3f".format(ps.l2TransErrM)} m", "${ps.l2.inlierCount}/${ps.landmarks.size}", color = LabColors.Danger)
                    Row10Table("Huber SE(3) LM", "${"%.2f".format(ps.huberRotErrDeg)}°", "${"%.3f".format(ps.huberTransErrM)} m", "${ps.huber.inlierCount}/${ps.landmarks.size}", color = LabColors.Success)

                    if (ps.huber.costHistory.size >= 2) {
                        PnpSparkline(ps.huber.costHistory)
                    }
                }
            }

            Column(
                modifier = Modifier
                    .fillMaxWidth()
                    .background(LabColors.Surface, RoundedCornerShape(14.dp))
                    .border(1.dp, LabColors.Border, RoundedCornerShape(14.dp))
                    .padding(14.dp),
                verticalArrangement = Arrangement.spacedBy(6.dp)
            ) {
                LabeledSlider10("Gross Outlier Fraction", "${"%.0f".format(outlierPct)}%", outlierPct, 0f..35f, LabColors.Danger, onOutlierChange)
                LabeledSlider10("Inlier Pixel Noise σ", "${"%.2f".format(pnpNoisePx)} px", pnpNoisePx, 0f..1.5f, LabColors.Gyro, onPnpNoiseChange)
                LabeledSlider10("Initial Pose Error", "${"%.0f".format(initPerturbDeg)}°", initPerturbDeg, 5f..35f, LabColors.Accel, onPerturbChange)
                LabeledSlider10("Huber Threshold δ", "${"%.1f".format(huberDelta)} px", huberDelta, 1.0f..8.0f, LabColors.Success, onHuberDeltaChange)
            }
        } else {
            LatexFormulaCard(
                latex = """s\,\Delta\bar{\mathbf{p}}_k - \mathbf{v}_k\Delta t_k - \tfrac{1}{2}\mathbf{g}_W\Delta t_k^2 = R_k\Delta\tilde{\mathbf{p}}_k, \quad \mathbf{v}_{k+1}-\mathbf{v}_k-\mathbf{g}_W\Delta t_k = R_k\Delta\tilde{\mathbf{v}}_k""",
                accentHex = "#10B981"
            )

            vioSolved?.let { vs ->
                val res = vs.result
                Column(
                    modifier = Modifier
                        .fillMaxWidth()
                        .background(LabColors.Surface, RoundedCornerShape(14.dp))
                        .border(1.dp, LabColors.Border, RoundedCornerShape(14.dp))
                        .padding(14.dp),
                    verticalArrangement = Arrangement.spacedBy(8.dp)
                ) {
                    val obs = res?.isScaleObservable == true
                    val bannerCol = if (obs) LabColors.Success else LabColors.Danger
                    Text(
                        text = if (obs) {
                            "SCALE OBSERVABLE! κ(A) = ${"%.1f".format(res!!.conditionNumber)} • Metric scale & g_W locked!"
                        } else {
                            "UNOBSERVABLE SCALE (Constant Velocity!): κ(A) = ${"%.1e".format(res?.conditionNumber ?: 1e9)} — excite acceleration!"
                        },
                        color = bannerCol,
                        fontSize = 11.5.sp,
                        fontWeight = FontWeight.Bold,
                        modifier = Modifier.fillMaxWidth().background(bannerCol.copy(alpha = 0.12f), RoundedCornerShape(8.dp)).padding(8.dp)
                    )

                    Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.SpaceBetween) {
                        StatCell10("True Scale s*", "${"%.2f".format(vs.sim.trueScaleMeters)} m", LabColors.Accent)
                        StatCell10(
                            "Est Scale s",
                            if (res != null && res.metricScale.isFinite() && res.metricScale in 0.01..20.0) "${"%.2f".format(res.metricScale)} m" else "N/A",
                            if (obs) LabColors.Success else LabColors.Danger
                        )
                        StatCell10("‖g_W‖", "${"%.2f".format(res?.gravityNorm ?: 0.0)} m/s²", LabColors.Accel)
                    }

                    Text(
                        text = "Forster O(1) Bias Jacobian error (δbₐ=${"%.2f".format(biasShiftMps2)} m/s²): ${"%.2f".format(vs.jacobianPosErrMm)} mm vs full re-integration",
                        color = LabColors.Gyro,
                        fontSize = 10.5.sp,
                        fontFamily = FontFamily.Monospace
                    )
                }
            }

            Column(
                modifier = Modifier
                    .fillMaxWidth()
                    .background(LabColors.Surface, RoundedCornerShape(14.dp))
                    .border(1.dp, LabColors.Border, RoundedCornerShape(14.dp))
                    .padding(14.dp),
                verticalArrangement = Arrangement.spacedBy(6.dp)
            ) {
                Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                    OutlinedButton(
                        onClick = { onAccelExcitationChange(0.0f) },
                        modifier = Modifier.weight(1f),
                        shape = RoundedCornerShape(10.dp)
                    ) {
                        Text("Constant Velocity!", fontSize = 11.5.sp, color = LabColors.Danger)
                    }
                    OutlinedButton(
                        onClick = { onAccelExcitationChange(2.6f) },
                        modifier = Modifier.weight(1f),
                        shape = RoundedCornerShape(10.dp)
                    ) {
                        Text("Excited 3D Arc", fontSize = 11.5.sp, color = LabColors.Success)
                    }
                }
                LabeledSlider10("True Metric Scale s*", "${"%.2f".format(trueScaleM)} m", trueScaleM, 0.3f..3.0f, LabColors.Accent, onTrueScaleChange)
                LabeledSlider10("Trajectory Acceleration", "${"%.2f".format(accelExcitation)} m/s²", accelExcitation, 0.0f..3.5f, LabColors.Success, onAccelExcitationChange)
                LabeledSlider10("Forster Bias Test δbₐ", "${"%.2f".format(biasShiftMps2)} m/s²", biasShiftMps2, 0.0f..0.4f, LabColors.Gyro, onBiasShiftChange)
            }
        }
        Spacer(modifier = Modifier.height(14.dp))
        }
    }
}

private fun buildPnPGlScene(k: CameraIntrinsics, ps: PnPSandboxResult): SceneState {
    val trails = ArrayList<SceneTrail>()
    fun mapPt(p: Vec3) = Vec3(p.x * 0.45, (p.z - 2.6) * 0.45, -p.y * 0.45)

    fun addFrustum(poseCW: SE3, r: Float, g: Float, b: Float) {
        val tWc = poseCW.inverse()
        val c = mapPt(tWc.translation)
        val corners = k.frustumCornersWorld(tWc, 0.65).map { mapPt(it) }
        trails.add(SceneTrail(listOf(corners[0], corners[1], corners[2], corners[3], corners[0]), r, g, b, breakJumpThreshold = 100.0, fadeAlongTrail = false))
        corners.forEach { corner ->
            trails.add(SceneTrail(listOf(c, corner), r, g, b, breakJumpThreshold = 100.0, fadeAlongTrail = false))
        }
    }

    addFrustum(ps.truePoseCW, 0.22f, 0.74f, 0.97f)      // Truth = Cyan
    addFrustum(ps.l2.poseCW, 0.96f, 0.25f, 0.37f)       // L2 = Red
    addFrustum(ps.huber.poseCW, 0.06f, 0.86f, 0.55f)    // Huber = Green

    return SceneState(
        showGrid = true,
        showUnitSphere = false,
        showWorldAxes = false,
        showPrimaryBody = false,
        trails = trails,
        pointClouds = listOf(ScenePointCloud(ps.landmarks.map { mapPt(it) }, 0.98f, 0.75f, 0.14f, alpha = 0.85f))
    )
}

private fun buildVioTrajectoryGlScene(vs: VioSimSolved): SceneState {
    val truePts = vs.sim.truePositionsMeters
    val scale = (1.5 / max(truePts.maxOfOrNull { it.norm() } ?: 1.0, 0.4)).coerceIn(0.3, 2.0)
    val trueGl = truePts.map { it * scale }
    val trails = ArrayList<SceneTrail>()
    trails.add(SceneTrail(trueGl, 0.22f, 0.74f, 0.97f, breakJumpThreshold = 100.0, fadeAlongTrail = false))

    val clouds = ArrayList<ScenePointCloud>()
    clouds.add(ScenePointCloud(trueGl, 0.22f, 0.74f, 0.97f, alpha = 0.95f))

    val vectors = ArrayList<SceneVector>()
    val res = vs.result
    if (res != null && res.isScaleObservable && res.metricScale in 0.05..20.0) {
        val estGl = vs.sim.unitlessPositions.map { it * (res.metricScale * scale) }
        trails.add(SceneTrail(estGl, 0.06f, 0.86f, 0.55f, breakJumpThreshold = 100.0, fadeAlongTrail = false))
        clouds.add(ScenePointCloud(estGl, 0.06f, 0.86f, 0.55f, alpha = 1.0f))
        vectors.add(SceneVector(res.gravityWorld.normalized() * 0.9, 0.96f, 0.25f, 0.37f, inBodyFrame = false, origin = Vec3.ZERO))
    }

    return SceneState(
        showGrid = true,
        showUnitSphere = false,
        showWorldAxes = true,
        showPrimaryBody = false,
        vectors = vectors,
        trails = trails,
        pointClouds = clouds
    )
}

@Composable
private fun PnpSparkline(history: List<Double>) {
    Column(
        modifier = Modifier
            .fillMaxWidth()
            .background(LabColors.Background, RoundedCornerShape(8.dp))
            .border(1.dp, LabColors.Border, RoundedCornerShape(8.dp))
            .padding(8.dp),
        verticalArrangement = Arrangement.spacedBy(4.dp)
    ) {
        Text(
            "Huber SE(3) LM RMS: ${"%.1f".format(history.first())} px → ${"%.1f".format(history.last())} px (${history.size - 1} steps)",
            color = LabColors.Success, fontSize = 10.5.sp, fontFamily = FontFamily.Monospace
        )
        Canvas(modifier = Modifier.fillMaxWidth().height(38.dp)) {
            val maxV = history.maxOrNull()?.coerceAtLeast(1.0) ?: 1.0
            val path = Path()
            history.forEachIndexed { idx, v ->
                val x = (idx.toFloat() / (history.size - 1).coerceAtLeast(1)) * size.width
                val y = size.height - (v / maxV).toFloat() * (size.height - 6f) - 3f
                if (idx == 0) path.moveTo(x, y) else path.lineTo(x, y)
                drawCircle(LabColors.Success, radius = 2.5f, center = Offset(x, y))
            }
            drawPath(path, color = LabColors.Success, style = Stroke(2f))
        }
    }
}

// =================================================================================================
// TAB 3: LIVE CAMERA2 + 200 HZ IMU VISUAL-INERTIAL METRIC SCALE LAB
// =================================================================================================

private data class TimedImuSample(
    val tsNs: Long,
    val omega: Vec3,
    val accel: Vec3
)

private fun preintegrateWindow(
    samples: List<TimedImuSample>,
    tStartNs: Long,
    tEndNs: Long
): ImuPreintegration {
    val pre = ImuPreintegrator()
    if (samples.size < 2 || tEndNs <= tStartNs) return pre.snapshot()
    var prevTs = samples.first().tsNs
    for (i in 1 until samples.size) {
        val cur = samples[i]
        val curTs = cur.tsNs
        if (curTs > tStartNs && prevTs < tEndNs) {
            val segStart = maxOf(prevTs, tStartNs)
            val segEnd = minOf(curTs, tEndNs)
            val dt = (segEnd - segStart) * 1e-9
            if (dt in 1e-5..0.1) {
                pre.integrate(cur.omega, cur.accel, dt)
            }
        }
        prevTs = curTs
        if (prevTs >= tEndNs) break
    }
    return pre.snapshot()
}

private fun averageAccelInWindow(
    samples: List<TimedImuSample>,
    tStartNs: Long,
    tEndNs: Long
): Vec3? {
    var sum = Vec3.ZERO
    var count = 0
    for (s in samples) {
        if (s.tsNs in tStartNs..tEndNs) {
            sum = sum + s.accel
            count++
        }
    }
    return if (count > 0) sum * (1.0 / count) else null
}

@Composable
private fun LiveImuTelemetryStrip(
    imuHub: ImuSensorHub,
    timestampSyncedToImu: Boolean
) {
    val imuSnap by imuHub.snapshot.collectAsState()
    Row(
        modifier = Modifier
            .fillMaxWidth()
            .background(LabColors.Surface, RoundedCornerShape(12.dp))
            .border(1.dp, LabColors.Border, RoundedCornerShape(12.dp))
            .padding(horizontal = 12.dp, vertical = 8.dp),
        horizontalArrangement = Arrangement.SpaceBetween
    ) {
        StatCell10("IMU Rate", "${"%.0f".format(imuSnap.gyroHz)} Hz", LabColors.Gyro)
        StatCell10("‖f‖", "${"%.2f".format(imuSnap.accel.norm())} m/s²", LabColors.Accel)
        StatCell10("‖ω‖", "${"%.2f".format(imuSnap.gyro.norm())} r/s", LabColors.Accent)
        StatCell10(
            label = "Clock Sync",
            value = if (timestampSyncedToImu) "BOOTTIME ✓" else "UNSYNCED",
            color = if (timestampSyncedToImu) LabColors.Success else LabColors.Accel
        )
    }
}

@Composable
private fun LiveCameraImuVioLab(
    renderer: GlSceneRenderer,
    controller: Camera2Controller,
    hasPermission: Boolean,
    onRequestPermission: () -> Unit
) {
    val context = LocalContext.current
    val lifecycleOwner = LocalLifecycleOwner.current
    val scope = rememberCoroutineScope()

    LaunchedEffect(controller) {
        controller.ensureProfileLoaded()
    }
    val profile by controller.profileState.collectAsState()
    val isStreaming by remember(controller) {
        controller.telemetry.map { it.streaming }.distinctUntilChanged()
    }.collectAsState(initial = false)

    val capW = 300
    val capH = 400
    val factoryK = remember(profile) { profile.intrinsicsForDisplay(capW, capH) }
    val rCb = remember(profile) { profile.displayCameraFromImuRotation() }

    var textureViewRef by remember { mutableStateOf<TextureView?>(null) }
    var surfaceTexRef by remember { mutableStateOf<SurfaceTexture?>(null) }

    // Bounded 200 Hz IMU ring buffer (~8 seconds at 200 Hz) for exact [t_kf0, t_kf1], [t_kf1, t_kf2] slicing
    val imuLock = remember { Any() }
    val imuRing = remember { ArrayDeque<TimedImuSample>(1600) }
    val latestAccelRef = remember { arrayOf(Vec3(0.0, 0.0, 9.81)) }
    val hasAccelSampleRef = remember { BooleanArray(1) }

    val imuHub = remember {
        ImuSensorHub(
            context = context,
            samplingDelay = 5_000, // 5,000 us = 200 Hz
            enabledChannels = setOf(ImuSensorChannel.ACCEL, ImuSensorChannel.GYRO),
            onAccelSample = { _, acc ->
                synchronized(imuLock) {
                    latestAccelRef[0] = acc
                    hasAccelSampleRef[0] = true
                }
            },
            onGyroSample = { tsNs, omega ->
                synchronized(imuLock) {
                    if (hasAccelSampleRef[0]) {
                        if (imuRing.size >= 1600) imuRing.removeFirst()
                        imuRing.addLast(TimedImuSample(tsNs, omega, latestAccelRef[0]))
                    }
                }
            }
        )
    }

    val hasReceivedAccel by remember(imuHub) {
        imuHub.snapshot.map { it.hasReceivedAccel }.distinctUntilChanged()
    }.collectAsState(initial = false)
    val hasRequiredImu = imuHub.hasGyro && imuHub.hasAccel

    var isCapturing by remember { mutableStateOf(false) }
    var activeCaptureJob by remember { mutableStateOf<Job?>(null) }
    var captureProgress by remember { mutableFloatStateOf(0f) }
    var statusText by remember { mutableStateOf("Hold steady aimed at a textured 3D desk/room, tap Start, then sidestep 25–40 cm sideways over 1.6 s.") }
    var liveResult by remember { mutableStateOf<LiveVioCaptureResult?>(null) }

    val shouldStreamCamera = hasPermission && liveResult == null
    DisposableEffect(lifecycleOwner, shouldStreamCamera) {
        if (shouldStreamCamera) {
            imuHub.start()
        } else {
            imuHub.stop()
            controller.stop()
        }
        val observer = LifecycleEventObserver { _, event ->
            when (event) {
                Lifecycle.Event.ON_RESUME -> {
                    if (shouldStreamCamera) {
                        imuHub.start()
                        val st = surfaceTexRef
                        if (st != null) controller.start(st, enableYuvFrames = true)
                    }
                }
                Lifecycle.Event.ON_PAUSE -> {
                    activeCaptureJob?.cancel()
                    activeCaptureJob = null
                    isCapturing = false
                    imuHub.stop()
                    controller.stop()
                }
                else -> Unit
            }
        }
        lifecycleOwner.lifecycle.addObserver(observer)
        onDispose {
            lifecycleOwner.lifecycle.removeObserver(observer)
            activeCaptureJob?.cancel()
            activeCaptureJob = null
            isCapturing = false
            imuHub.stop()
            controller.stop()
        }
    }

    // Build OpenGL Metric 3D Reconstruction scene from live VIO result
    val liveGlScene = remember(liveResult, factoryK) {
        val lr = liveResult ?: return@remember SceneState()
        val scale = (1.6 / max(lr.medianDepthMeters, 0.4)).coerceIn(0.25, 2.2)
        val cloudGl = lr.metricCloudWorld.map { it * scale }
        val camPtsGl = lr.cameraPosesWorld.map { it.translation * scale }
        val trails = ArrayList<SceneTrail>()
        if (camPtsGl.size >= 2) {
            trails.add(SceneTrail(camPtsGl, 0.98f, 0.75f, 0.14f, breakJumpThreshold = 100.0, fadeAlongTrail = false))
        }
        lr.cameraPosesWorld.forEachIndexed { idx, tWc ->
            val corners = factoryK.frustumCornersWorld(tWc, 0.18).map { it * scale }
            val c = tWc.translation * scale
            val r = if (idx == 0) 0.22f else 0.98f
            val g = if (idx == 0) 0.74f else 0.75f
            val b = if (idx == 0) 0.97f else 0.14f
            trails.add(SceneTrail(listOf(corners[0], corners[1], corners[2], corners[3], corners[0]), r, g, b, breakJumpThreshold = 100.0, fadeAlongTrail = false))
            corners.forEach { corner ->
                trails.add(SceneTrail(listOf(c, corner), r, g, b, breakJumpThreshold = 100.0, fadeAlongTrail = false))
            }
        }
        SceneState(
            showGrid = true,
            showUnitSphere = false,
            showWorldAxes = true,
            showPrimaryBody = false,
            trails = trails,
            pointClouds = listOf(ScenePointCloud(cloudGl, 0.06f, 0.86f, 0.55f, alpha = 0.95f))
        )
    }

    if (!hasPermission) {
        Column(
            modifier = Modifier
                .fillMaxSize()
                .padding(horizontal = 14.dp, vertical = 10.dp),
            verticalArrangement = Arrangement.spacedBy(10.dp)
        ) {
            Column(
                modifier = Modifier
                    .fillMaxWidth()
                    .background(LabColors.Surface, RoundedCornerShape(16.dp))
                    .border(1.dp, LabColors.Border, RoundedCornerShape(16.dp))
                    .padding(20.dp),
                verticalArrangement = Arrangement.spacedBy(10.dp),
                horizontalAlignment = Alignment.CenterHorizontally
            ) {
                Text("Camera2 Permission Needed", color = LabColors.TextPrimary, fontSize = 16.sp, fontWeight = FontWeight.Bold)
                Text(
                    "Grant camera access to fuse live Camera2 frames with high-rate accelerometer & gyroscope Forster preintegration for real metric scale recovery.",
                    color = LabColors.TextSecondary, fontSize = 13.sp, lineHeight = 19.sp
                )
                Button(
                    onClick = onRequestPermission,
                    shape = RoundedCornerShape(10.dp),
                    colors = ButtonDefaults.buttonColors(containerColor = LabColors.Accent, contentColor = LabColors.Background)
                ) {
                    Text("Enable Camera2", fontWeight = FontWeight.Bold)
                }
            }
        }
        return
    }

    if (liveResult == null) {
        Column(
            modifier = Modifier
                .fillMaxSize()
                .verticalScroll(rememberScrollState())
                .padding(horizontal = 14.dp, vertical = 10.dp),
            verticalArrangement = Arrangement.spacedBy(10.dp)
        ) {
            // Isolated leaf telemetry strip (20 Hz IMU recompositions stay inside this row only)
            LiveImuTelemetryStrip(imuHub = imuHub, timestampSyncedToImu = profile.timestampSyncedToImu)

            if (!hasRequiredImu) {
                Text(
                    text = "Hardware Gyroscope + Accelerometer required for Forster IMU preintegration (missing on this device).",
                    color = LabColors.Danger,
                    fontSize = 11.5.sp,
                    modifier = Modifier
                        .fillMaxWidth()
                        .background(LabColors.Surface, RoundedCornerShape(10.dp))
                        .border(1.dp, LabColors.Danger.copy(alpha = 0.5f), RoundedCornerShape(10.dp))
                        .padding(10.dp)
                )
            }

            Box(
                modifier = Modifier
                    .fillMaxWidth()
                    .aspectRatio(3f / 4f)
                    .clip(RoundedCornerShape(16.dp))
                    .background(Color.Black)
                    .border(1.dp, if (isCapturing) LabColors.Success else LabColors.Border, RoundedCornerShape(16.dp))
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
                                    controller.start(surface, enableYuvFrames = true)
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
                Text(
                    text = statusText,
                    color = LabColors.TextPrimary,
                    fontSize = 11.sp,
                    modifier = Modifier
                        .align(Alignment.TopStart)
                        .padding(10.dp)
                        .background(LabColors.Background.copy(alpha = 0.84f), RoundedCornerShape(8.dp))
                        .padding(horizontal = 8.dp, vertical = 5.dp)
                )
            }

            if (isCapturing) {
                LinearProgressIndicator(
                    progress = { captureProgress },
                    modifier = Modifier.fillMaxWidth().height(8.dp).clip(RoundedCornerShape(4.dp)),
                    color = LabColors.Success,
                    trackColor = LabColors.Surface
                )
            }

            Button(
                onClick = {
                    val tv = textureViewRef ?: return@Button
                    isCapturing = true
                    captureProgress = 0f
                    activeCaptureJob?.cancel()
                    activeCaptureJob = scope.launch {
                        try {
                            suspend fun captureKeyframe(): Triple<GrayImage, Long, Long>? {
                                val hw = controller.captureTimestampedGrayFrame(capW, capH, timeoutMs = 1000L)
                                if (hw != null) {
                                    return Triple(hw.gray, hw.sensorTimestampNs, hw.systemElapsedNs)
                                }
                                // Fallback only if YUV ImageReader timed out on a legacy HAL
                                val sysNs = SystemClock.elapsedRealtimeNanos()
                                val bmp = tv.getBitmap(capW, capH) ?: return null
                                val gray = withContext(Dispatchers.Default) {
                                    val px = IntArray(capW * capH)
                                    bmp.getPixels(px, 0, capW, 0, 0, capW, capH)
                                    GrayImage.fromArgbPixels(px, capW, capH)
                                }
                                bmp.recycle()
                                return Triple(gray, sysNs, sysNs)
                            }

                            // Phase 0: Hold steady for 300ms so IMU ring records resting gravity
                            statusText = "Hold steady… measuring resting gravity g_W (0.3s)"
                            repeat(6) {
                                delay(50)
                                captureProgress = (it + 1) * 0.025f
                            }

                            // Lock Keyframe 0 with hardware SENSOR_TIMESTAMP
                            val kf0 = captureKeyframe()
                            if (kf0 == null) {
                                statusText = "Could not capture Keyframe 0 — retry."
                                return@launch
                            }

                            statusText = "SIDESTEP NOW! Smoothly move 25–40 cm sideways →"
                            repeat(16) { step ->
                                delay(50)
                                captureProgress = 0.15f + (step + 1) / 16f * 0.42f
                            }

                            // Lock Keyframe 1 (midway)
                            val kf1 = captureKeyframe()
                            if (kf1 == null) {
                                statusText = "Keyframe 1 capture interrupted — retry."
                                return@launch
                            }

                            statusText = "Keep sidestepping smoothly to end position →"
                            repeat(16) { step ->
                                delay(50)
                                captureProgress = 0.57f + (step + 1) / 16f * 0.43f
                            }

                            // Lock Keyframe 2 (end)
                            val kf2 = captureKeyframe()
                            if (kf2 == null) {
                                statusText = "Keyframe 2 capture interrupted — retry."
                                return@launch
                            }

                            // Allow final IMU events up to t_kf2 to drain into the ring buffer
                            delay(35)
                            val imuSamples = synchronized(imuLock) { imuRing.toList() }

                            val (t0ImuNs, t1ImuNs, t2ImuNs) = if (profile.timestampSyncedToImu) {
                                Triple(kf0.second, kf1.second, kf2.second)
                            } else {
                                // Calibrate clock offset between UNKNOWN camera clock and CLOCK_BOOTTIME IMU clock
                                val avgOffsetNs = ((kf0.third - kf0.second) + (kf1.third - kf1.second) + (kf2.third - kf2.second)) / 3L
                                Triple(kf0.second + avgOffsetNs, kf1.second + avgOffsetNs, kf2.second + avgOffsetNs)
                            }

                            val restAccelB0 = averageAccelInWindow(imuSamples, t0ImuNs - 320_000_000L, t0ImuNs)
                                ?: synchronized(imuLock) { latestAccelRef[0] }
                            val gWorldInB0 = -restAccelB0 // Since f_rest = -g_B0

                            statusText = "Fusing 3 Keyframes (8-Pt RANSAC + SE(3) PnP + Forster VIO)..."
                            val res = withContext(Dispatchers.Default) {
                                val pre01 = preintegrateWindow(imuSamples, t0ImuNs, t1ImuNs)
                                val pre12 = preintegrateWindow(imuSamples, t1ImuNs, t2ImuNs)
                                runLiveVioFusion(
                                    g0 = kf0.first,
                                    g1 = kf1.first,
                                    g2 = kf2.first,
                                    k = factoryK,
                                    rCb = rCb,
                                    pre01 = pre01,
                                    pre12 = pre12,
                                    gravityInB0 = gWorldInB0
                                )
                            }
                            if (res != null) {
                                liveResult = res
                                imuHub.stop()
                                controller.stop()
                            } else {
                                statusText = "Not enough visual feature tracks across the 3 frames. Aim at a rich textured desk/room and sidestep slightly slower (20–35 cm)."
                            }
                        } finally {
                            isCapturing = false
                            activeCaptureJob = null
                        }
                    }
                },
                enabled = hasRequiredImu && hasReceivedAccel && isStreaming && !isCapturing,
                modifier = Modifier.fillMaxWidth(),
                shape = RoundedCornerShape(12.dp),
                colors = ButtonDefaults.buttonColors(containerColor = LabColors.Accent, contentColor = LabColors.Background)
            ) {
                Text(
                    text = when {
                        !hasRequiredImu -> "Gyroscope + Accelerometer Required"
                        !hasReceivedAccel -> "Waiting for IMU Samples..."
                        isCapturing -> "Recording Camera2 + 200 Hz IMU..."
                        else -> "Start 1.6s Live VIO Sidestep Capture"
                    },
                    fontSize = 13.sp,
                    fontWeight = FontWeight.Bold
                )
            }
            Spacer(modifier = Modifier.height(14.dp))
        }
    } else {
        val lr = liveResult!!
        // Pin Viewport3D outside verticalScroll so SurfaceView never clips & stays idle (RENDERMODE_WHEN_DIRTY)
        Column(
            modifier = Modifier
                .fillMaxSize()
                .padding(horizontal = 14.dp, vertical = 10.dp),
            verticalArrangement = Arrangement.spacedBy(10.dp)
        ) {
            ViewportOverlayContainer(height = 290.dp) {
                Viewport3D(renderer = renderer, sceneState = liveGlScene, modifier = Modifier.fillMaxSize())
                Row(
                    modifier = Modifier
                        .align(Alignment.BottomStart)
                        .padding(8.dp)
                        .background(LabColors.Background.copy(alpha = 0.84f), RoundedCornerShape(8.dp))
                        .padding(horizontal = 8.dp, vertical = 4.dp),
                    horizontalArrangement = Arrangement.spacedBy(8.dp)
                ) {
                    Text("Metric 3D (${lr.metricCloudWorld.size} pts)", color = LabColors.Success, fontSize = 10.sp, fontWeight = FontWeight.Bold)
                    Text("─ 3-KF Trajectory", color = LabColors.Accel, fontSize = 10.sp, fontWeight = FontWeight.Bold)
                }
            }

            Column(
                modifier = Modifier
                    .weight(1f)
                    .verticalScroll(rememberScrollState()),
                verticalArrangement = Arrangement.spacedBy(10.dp)
            ) {
                // Full VIO Fusion Diagnostics Card
                Column(
                    modifier = Modifier
                        .fillMaxWidth()
                        .background(LabColors.Surface, RoundedCornerShape(14.dp))
                        .border(1.dp, LabColors.Border, RoundedCornerShape(14.dp))
                        .padding(14.dp),
                    verticalArrangement = Arrangement.spacedBy(8.dp)
                ) {
                    Text("Live Visual-Inertial Metric Scale Result", color = LabColors.Accent, fontSize = 12.5.sp, fontWeight = FontWeight.Bold)

                    val sr = lr.scaleResult
                    val obs = sr != null && sr.metricScale.isFinite() && sr.metricScale > 0.02
                    Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.SpaceBetween) {
                        StatCell10("Est Sidestep", if (obs) "${"%.1f".format(lr.baselineMeters * 100.0)} cm" else "Low Accel", if (obs) LabColors.Success else LabColors.Danger)
                        StatCell10("Scene Depth", if (obs) "${"%.2f".format(lr.medianDepthMeters)} m" else "—", LabColors.Accent)
                        StatCell10("IMU Samples", "${lr.pre01.sampleCount + lr.pre12.sampleCount}", LabColors.Gyro)
                    }

                    // Hand-Eye Camera vs IMU rotation agreement
                    Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.SpaceBetween) {
                        StatCell10("Visual Δθ", "${"%.1f".format(lr.visRotDeg)}°", LabColors.Accent)
                        StatCell10("IMU Δθ", "${"%.1f".format(lr.imuRotDeg)}°", LabColors.Accel)
                        StatCell10("R_CB Err", "${"%.1f".format(lr.handEyeConsistencyDeg)}°", LabColors.Success)
                    }

                    Text(
                        text = "KF0↔KF2: ${lr.inliers02} RANSAC inliers • KF1 SE(3) PnP: " +
                            if (lr.usedPnPForKf1) "${lr.sharedPnPCount} 3-view pts (RMS ${"%.2f".format(lr.pnpRmsPx)} px)" else "IMU-assisted midpoint",
                        color = LabColors.TextSecondary,
                        fontSize = 10.5.sp,
                        fontFamily = FontFamily.Monospace
                    )
                    if (sr != null) {
                        Text(
                            text = "Forster Δp₀₁=${"%.2f".format(lr.pre01.deltaP.norm())}m  Δp₁₂=${"%.2f".format(lr.pre12.deltaP.norm())}m  •  κ(A)=${"%.1f".format(sr.conditionNumber)}",
                            color = LabColors.TextSecondary,
                            fontSize = 10.5.sp,
                            fontFamily = FontFamily.Monospace
                        )
                    }

                    OutlinedButton(
                        onClick = {
                            liveResult = null
                            statusText = "Hold steady aimed at a textured 3D desk/room, tap Start, then sidestep 25–40 cm sideways over 1.6 s."
                        },
                        modifier = Modifier.fillMaxWidth(),
                        shape = RoundedCornerShape(10.dp)
                    ) {
                        Text("Run Another Live VIO Sidestep", fontSize = 12.sp, color = LabColors.Accent)
                    }
                }
                Spacer(modifier = Modifier.height(14.dp))
            }
        }
    }
}

/**
 * Full 3-Keyframe Live Visual-Inertial Pipeline:
 *  1. Shi-Tomasi + ZNCC + 8-Point Sampson RANSAC + Cheirality on widest baseline KF0 <-> KF2
 *  2. Huber SE(3) PnP localization of midpoint KF1 against KF0-KF2 triangulated landmarks
 *  3. Camera-IMU extrinsic rotation consistency check via profile-derived R_CB
 *  4. Forster Preintegration (sliced strictly over [t_kf0, t_kf1] and [t_kf1, t_kf2]) + Linear VIO scale recovery
 */
private fun runLiveVioFusion(
    g0: GrayImage,
    g1: GrayImage,
    g2: GrayImage,
    k: CameraIntrinsics,
    rCb: SO3,
    pre01: ImuPreintegration,
    pre12: ImuPreintegration,
    gravityInB0: Vec3
): LiveVioCaptureResult? {
    val f0 = ImageFeatures.detectShiTomasiCorners(g0, maxCorners = 240, minDistance = 9)
    val f1 = ImageFeatures.detectShiTomasiCorners(g1, maxCorners = 240, minDistance = 9)
    val f2 = ImageFeatures.detectShiTomasiCorners(g2, maxCorners = 240, minDistance = 9)

    val m02 = ImageFeatures.matchFeaturesZncc(g0, f0, g2, f2, maxDispPx = 135.0, minZncc = 0.68)
    val ransac02 = EpipolarGeometry.estimateFundamentalRansac(m02, sampsonThreshPx = 2.8, maxIters = 450) ?: return null
    if (ransac02.inliers.size < 10) return null

    val e02 = EpipolarGeometry.essentialFromFundamental(ransac02.f, k)
    val decomp02 = EpipolarGeometry.decomposeEssentialAndCheirality(e02, ransac02.inliers, k) ?: return null
    if (decomp02.validPoints.size < 6) return null

    // Camera 2 position in Camera 0 frame (unitless: ||C2|| = 1.0)
    val tC0C2 = decomp02.bestPose21.inverse()
    val c2Unit = tC0C2.translation

    // Try 3-view Huber SE(3) PnP to localize KF1 in the exact same unitless SfM map!
    val m01 = ImageFeatures.matchFeaturesZncc(g0, f0, g1, f1, maxDispPx = 95.0, minZncc = 0.68)
    val pnp3d = ArrayList<Vec3>()
    val pnp2d = ArrayList<Vec2>()
    for (tri in decomp02.validPoints) {
        val match = m01.firstOrNull { (p0, _) -> (p0 - tri.pixel1).norm() < 2.5 }
        if (match != null) {
            pnp3d.add(tri.pointCam1)
            pnp2d.add(match.second)
        }
    }

    val rB0B1 = pre01.deltaR
    val rB0B2 = (pre01.deltaR * pre12.deltaR).reorthogonalize()

    // Check Visual vs IMU total rotation consistency across 0 -> 2 via R_CB
    val visDeltaRC = tC0C2.rotation // R_{C0 C2}
    val imuPredRC = rCb * rB0B2 * rCb.inverse()
    val visRotDeg = visDeltaRC.log().norm() * 180.0 / PI
    val imuRotDeg = imuPredRC.log().norm() * 180.0 / PI
    val handEyeConsistencyDeg = (visDeltaRC.inverse() * imuPredRC).log().norm() * 180.0 / PI

    var usedPnP = false
    var pnpRms = 0.0
    val c1Unit: Vec3 = if (pnp3d.size >= 6) {
        val midRotC0C1 = rCb * rB0B1 * rCb.inverse()
        val initT10 = SE3(midRotC0C1, c2Unit * 0.5).inverse()
        val pnp = VisualInertial.solvePnPSe3(pnp3d, pnp2d, k, initT10, huberDeltaPx = 2.5)
        val c1Cand = pnp.poseCW.inverse().translation
        if (c1Cand.norm().isFinite() && c1Cand.norm() < 3.0) {
            usedPnP = true
            pnpRms = pnp.finalRmsPx
            c1Cand
        } else {
            c2Unit * (pre01.dtTotal / (pre01.dtTotal + pre12.dtTotal).coerceAtLeast(1e-3))
        }
    } else {
        c2Unit * (pre01.dtTotal / (pre01.dtTotal + pre12.dtTotal).coerceAtLeast(1e-3))
    }

    // Express unitless camera/body positions in Body 0 frame (World = Body 0 frame where g_W = gravityInB0!)
    val rBc = rCb.inverse()
    val unitPosB0 = listOf(Vec3.ZERO, rBc * c1Unit, rBc * c2Unit)
    val bodyRots = listOf(SO3.IDENTITY, rB0B1, rB0B2)

    val scaleRes = VisualInertial.solveMetricScaleAndGravity(
        bodyRotationsWorld = bodyRots,
        unitlessPositionsWorld = unitPosB0,
        preintegrations = listOf(pre01, pre12),
        knownGravityWorld = gravityInB0
    )

    val metricScale = if (scaleRes != null && scaleRes.metricScale.isFinite() && scaleRes.metricScale in 0.03..5.0) {
        scaleRes.metricScale
    } else {
        0.30 // graceful visual fallback for 3D viewer if motion had tiny acceleration
    }

    val baselineMeters = (c2Unit.norm() * metricScale)
    val medianDepthMeters = decomp02.medianDepthCam1 * metricScale

    // Map metric 3D cloud & 3 camera frustums cleanly into Z-up upright OpenGL frame (+Y forward, +Z up)
    val rUp = SO3(
        com.robotics.textbook.math.Mat3(
            1.0, 0.0, 0.0,
            0.0, 0.0, 1.0,
            0.0, -1.0, 0.0
        )
    )
    val metricCloud = decomp02.validPoints.map { rUp * (it.pointCam1 * metricScale) }
    val camPoses = listOf(
        SE3(SO3.IDENTITY, Vec3.ZERO),
        SE3(rCb * rB0B1 * rCb.inverse(), c1Unit * metricScale),
        SE3(tC0C2.rotation, c2Unit * metricScale)
    ).map { SE3(rUp * it.rotation, rUp * it.translation) }

    return LiveVioCaptureResult(
        inliers02 = ransac02.inliers.size,
        sharedPnPCount = pnp3d.size,
        usedPnPForKf1 = usedPnP,
        pnpRmsPx = pnpRms,
        visRotDeg = visRotDeg,
        imuRotDeg = imuRotDeg,
        handEyeConsistencyDeg = handEyeConsistencyDeg,
        pre01 = pre01,
        pre12 = pre12,
        scaleResult = scaleRes,
        baselineMeters = baselineMeters,
        medianDepthMeters = medianDepthMeters,
        metricCloudWorld = metricCloud,
        cameraPosesWorld = camPoses
    )
}

@Composable
private fun Row10Table(c0: String, c1: String, c2: String, c3: String, isHeader: Boolean = false, color: Color = LabColors.TextPrimary) {
    Row(
        modifier = Modifier
            .fillMaxWidth()
            .background(if (isHeader) LabColors.Background else Color.Transparent, RoundedCornerShape(6.dp))
            .padding(horizontal = 8.dp, vertical = if (isHeader) 5.dp else 2.dp),
        horizontalArrangement = Arrangement.SpaceBetween
    ) {
        Text(c0, color = if (isHeader) LabColors.TextSecondary else color, fontSize = 10.5.sp, fontWeight = FontWeight.Bold, modifier = Modifier.weight(1.35f))
        Text(c1, color = if (isHeader) LabColors.Accent else color, fontSize = 10.5.sp, fontFamily = FontFamily.Monospace, modifier = Modifier.weight(0.9f))
        Text(c2, color = if (isHeader) LabColors.Accel else color, fontSize = 10.5.sp, fontFamily = FontFamily.Monospace, modifier = Modifier.weight(1.0f))
        Text(c3, color = if (isHeader) LabColors.Success else color, fontSize = 10.5.sp, fontFamily = FontFamily.Monospace, modifier = Modifier.weight(0.85f))
    }
}

@Composable
private fun StatCell10(label: String, value: String, color: Color) {
    Column(horizontalAlignment = Alignment.CenterHorizontally) {
        Text(label, color = LabColors.TextSecondary, fontSize = 10.sp)
        Text(value, color = color, fontSize = 12.5.sp, fontFamily = FontFamily.Monospace, fontWeight = FontWeight.Bold)
    }
}

@Composable
private fun LabeledSlider10(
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
