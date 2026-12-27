package com.robotics.textbook.ui.chapters

import android.Manifest
import android.content.pm.PackageManager
import android.graphics.Bitmap
import android.graphics.SurfaceTexture
import android.view.TextureView
import androidx.activity.compose.rememberLauncherForActivityResult
import androidx.activity.result.contract.ActivityResultContracts
import androidx.compose.foundation.Canvas
import androidx.compose.foundation.Image
import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.clickable
import androidx.compose.foundation.gestures.detectDragGestures
import androidx.compose.foundation.gestures.detectTapGestures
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
import androidx.compose.runtime.rememberUpdatedState
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.PathEffect
import androidx.compose.ui.graphics.asImageBitmap
import androidx.compose.ui.graphics.drawscope.Stroke
import androidx.compose.ui.input.pointer.pointerInput
import androidx.compose.ui.layout.ContentScale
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
import com.robotics.textbook.math.CheiralityCandidate
import com.robotics.textbook.math.EpipolarGeometry
import com.robotics.textbook.math.EssentialDecompositionResult
import com.robotics.textbook.math.FundamentalResult
import com.robotics.textbook.math.GrayImage
import com.robotics.textbook.math.ImageFeatures
import com.robotics.textbook.math.Mat3
import com.robotics.textbook.math.RansacFundamentalResult
import com.robotics.textbook.math.SE3
import com.robotics.textbook.math.SO3
import com.robotics.textbook.math.Vec2
import com.robotics.textbook.math.Vec3
import com.robotics.textbook.ui.components.ChapterLabShell
import com.robotics.textbook.ui.components.LatexFormulaCard
import com.robotics.textbook.ui.components.ViewportOverlayContainer
import com.robotics.textbook.ui.theme.LabColors
import com.robotics.textbook.ui.theme.LabIcons
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.flow.distinctUntilChanged
import kotlinx.coroutines.flow.map
import kotlinx.coroutines.launch
import kotlinx.coroutines.withContext
import kotlin.math.PI
import kotlin.math.acos
import kotlin.math.hypot
import kotlin.math.sqrt

private enum class Chapter9Tab(val label: String) {
    READ("Read"),
    SANDBOX("Sandbox"),
    STEREO_LAB("Live Stereo 3D")
}

private enum class SandboxDisplayMode(val label: String) {
    DUAL_EPIPOLAR("Dual Epipolar Views"),
    SCENE_3D("3D Stereo Scene")
}

private enum class LiveStereoDisplayMode(val label: String) {
    EPIPOLAR_LINES("Epipolar Lines"),
    CLOUD_3D("3D Point Cloud")
}

private data class SandboxSolvedState(
    val pts1: List<Vec2>,
    val pts2: List<Vec2>,
    val groundTruth3d: List<Vec3>,
    val normF: FundamentalResult?,
    val rawF: FundamentalResult?,
    val decomp: EssentialDecompositionResult?,
    val rotErrDeg: Double,
    val transErrDeg: Double,
    val rms3dScaleAligned: Double
)

private data class LiveStereoResult(
    val bmp1: Bitmap,
    val bmp2: Bitmap,
    val ransac: RansacFundamentalResult,
    val decomp: EssentialDecompositionResult,
    val totalMatches: Int
)

/**
 * Right-handed rotation mapping Camera 1 frame (+X right, +Y down, +Z forward)
 * into our Z-up OpenGL scene (+X right, +Y forward, +Z up) so frustums stand upright.
 */
private fun camToGlWorld(p: Vec3, centerZ: Double, scale: Double): Vec3 =
    Vec3(p.x * scale, (p.z - centerZ) * scale, -p.y * scale)

private fun buildStereoGlScene(
    k: CameraIntrinsics,
    pose21: SE3,
    triPointsCam1: List<Vec3>,
    groundTruthCam1: List<Vec3> = emptyList(),
    highlightedPointCam1: Vec3? = null
): SceneState {
    val tW1 = SE3.IDENTITY
    val tW2 = pose21.inverse() // Camera 2 in Camera 1 coordinates
    val c1 = tW1.translation
    val c2 = tW2.translation

    val depths = triPointsCam1.map { it.z }.filter { it > 0.05 && it < 40.0 }.sorted()
    val medZ = if (depths.isNotEmpty()) depths[depths.size / 2] else 2.5
    val centerZ = medZ * 0.55
    val scale = (2.1 / medZ.coerceIn(0.8, 12.0)).coerceIn(0.25, 1.6)
    val frustumDepth = (medZ * 0.22).coerceIn(0.32, 0.95)

    fun mapPt(p: Vec3) = camToGlWorld(p, centerZ, scale)

    val trails = ArrayList<SceneTrail>()

    fun addFrustum(tWc: SE3, r: Float, g: Float, b: Float) {
        val center = mapPt(tWc.translation)
        val corners = k.frustumCornersWorld(tWc, frustumDepth).map { mapPt(it) }
        trails.add(SceneTrail(listOf(corners[0], corners[1], corners[2], corners[3], corners[0]), r, g, b, breakJumpThreshold = 100.0, fadeAlongTrail = false))
        corners.forEach { corner ->
            trails.add(SceneTrail(listOf(center, corner), r, g, b, breakJumpThreshold = 100.0, fadeAlongTrail = false))
        }
    }

    // Camera 1 (Cyan) & Camera 2 (Amber)
    addFrustum(tW1, 0.22f, 0.74f, 0.97f)
    addFrustum(tW2, 0.98f, 0.75f, 0.14f)

    // Highlighted epipolar triangle rays (C1 -> X and C2 -> X)
    if (highlightedPointCam1 != null) {
        val xGl = mapPt(highlightedPointCam1)
        trails.add(SceneTrail(listOf(mapPt(c1), xGl), 0.06f, 0.73f, 0.51f, breakJumpThreshold = 100.0, fadeAlongTrail = false))
        trails.add(SceneTrail(listOf(mapPt(c2), xGl), 0.06f, 0.73f, 0.51f, breakJumpThreshold = 100.0, fadeAlongTrail = false))
    }

    // Baseline vector from C1 -> C2
    val c1Gl = mapPt(c1)
    val c2Gl = mapPt(c2)
    val baselineVec = SceneVector(
        value = c2Gl - c1Gl,
        r = 0.96f, g = 0.25f, b = 0.37f,
        inBodyFrame = false,
        origin = c1Gl
    )

    val clouds = ArrayList<ScenePointCloud>()
    if (groundTruthCam1.isNotEmpty()) {
        clouds.add(ScenePointCloud(groundTruthCam1.map { mapPt(it) }, 0.58f, 0.64f, 0.72f, alpha = 0.45f))
    }
    if (triPointsCam1.isNotEmpty()) {
        clouds.add(ScenePointCloud(triPointsCam1.map { mapPt(it) }, 0.06f, 0.86f, 0.55f, alpha = 0.96f))
    }
    if (highlightedPointCam1 != null) {
        clouds.add(ScenePointCloud(listOf(mapPt(highlightedPointCam1)), 0.98f, 0.75f, 0.14f, alpha = 1.0f))
    }

    return SceneState(
        showGrid = true,
        showUnitSphere = false,
        showWorldAxes = false,
        showPrimaryBody = false,
        vectors = listOf(baselineVec),
        trails = trails,
        pointClouds = clouds
    )
}

@Composable
fun Chapter9Screen(onBack: () -> Unit) {
    val context = LocalContext.current
    var activeTab by remember { mutableStateOf(Chapter9Tab.READ) }

    val sandboxRenderer = remember { GlSceneRenderer().apply { pointSizePx = 18f } }
    val liveRenderer = remember { GlSceneRenderer().apply { pointSizePx = 16f } }

    // Sandbox sliders
    var baselineX by remember { mutableFloatStateOf(0.85f) }
    var baselineZ by remember { mutableFloatStateOf(0.15f) }
    var yawToeInDeg by remember { mutableFloatStateOf(-12f) }
    var noiseStdPx by remember { mutableFloatStateOf(0.25f) }

    // Live Camera2 state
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
        Chapter9Tab.READ -> "Track 2 • Essential/Fundamental Matrices & Triangulation"
        Chapter9Tab.SANDBOX -> "Tap or Drag Left View for Epipolar Line • Cheirality & 3D Cloud"
        Chapter9Tab.STEREO_LAB -> "Sidestep 2 Photos • 8-Pt RANSAC Epipolar Lines & 3D SfM"
    }

    ChapterLabShell(
        title = "Ch 9: Epipolar & Triangulation",
        subtitle = subtitle,
        onBack = onBack,
        tabLabels = Chapter9Tab.entries.map { it.label },
        selectedTabIndex = activeTab.ordinal,
        onSelectTab = { activeTab = Chapter9Tab.entries[it] },
        chapter = CHAPTER_9_TEXTBOOK,
        onOpenLab = { key ->
            when (key) {
                "sandbox" -> activeTab = Chapter9Tab.SANDBOX
                "stereo_lab" -> activeTab = Chapter9Tab.STEREO_LAB
            }
        },
        isReadTab = activeTab == Chapter9Tab.READ,
        topBarActions = {
            if (activeTab == Chapter9Tab.SANDBOX) {
                IconButton(onClick = {
                    baselineX = 0.85f
                    baselineZ = 0.15f
                    yawToeInDeg = -12f
                    noiseStdPx = 0.25f
                }) {
                    Icon(LabIcons.RestartAlt, contentDescription = "Reset Stereo Rig")
                }
            }
        }
    ) {
        when (activeTab) {
            Chapter9Tab.SANDBOX -> EpipolarSandboxView(
                renderer = sandboxRenderer,
                baselineX = baselineX,
                baselineZ = baselineZ,
                yawToeInDeg = yawToeInDeg,
                noiseStdPx = noiseStdPx,
                onBaselineXChange = { baselineX = it },
                onBaselineZChange = { baselineZ = it },
                onYawChange = { yawToeInDeg = it },
                onNoiseChange = { noiseStdPx = it }
            )

            Chapter9Tab.STEREO_LAB -> LiveStereoSfmLab(
                renderer = liveRenderer,
                controller = cameraController,
                hasPermission = hasCameraPerm,
                onRequestPermission = { permissionLauncher.launch(Manifest.permission.CAMERA) }
            )

            Chapter9Tab.READ -> Unit
        }
    }
}

// =================================================================================================
// TAB 2: INTERACTIVE EPIPOLAR & 3D TRIANGULATION SANDBOX
// =================================================================================================

@Composable
private fun EpipolarSandboxView(
    renderer: GlSceneRenderer,
    baselineX: Float,
    baselineZ: Float,
    yawToeInDeg: Float,
    noiseStdPx: Float,
    onBaselineXChange: (Float) -> Unit,
    onBaselineZChange: (Float) -> Unit,
    onYawChange: (Float) -> Unit,
    onNoiseChange: (Float) -> Unit
) {
    val imgW = 360
    val imgH = 300
    val virtK = remember {
        CameraIntrinsics(fx = 360.0, fy = 360.0, cx = imgW * 0.5, cy = imgH * 0.5, width = imgW, height = imgH)
    }
    val scene3d = remember { EpipolarGeometry.generateMultiDepthScene() }

    var displayMode by remember { mutableStateOf(SandboxDisplayMode.DUAL_EPIPOLAR) }
    var queryLeftNorm by remember { mutableStateOf(Vec2(0.36, 0.54)) }
    var solved by remember { mutableStateOf<SandboxSolvedState?>(null) }

    // Camera 2 position in world (Camera 1) frame is C2 = (+baselineX, 0, +baselineZ)
    // Relative pose T_21 = [R | t] has t = -R * C2
    val trueRot21 = remember(yawToeInDeg) { SO3.exp(Vec3(0.02, -yawToeInDeg * PI / 180.0, 0.01)) }
    val c2World = remember(baselineX, baselineZ) { Vec3(baselineX.toDouble(), 0.04, baselineZ.toDouble()) }
    val truePose21 = remember(trueRot21, c2World) { SE3(trueRot21, -(trueRot21 * c2World)) }

    // Solve 8-point F (Normalized vs Raw), E -> 4-fold cheirality, and DLT triangulation off-main-thread
    LaunchedEffect(truePose21, noiseStdPx) {
        solved = withContext(Dispatchers.Default) {
            val rng = java.util.Random(2026L)
            val triples = scene3d.mapNotNull { pw ->
                val u1 = virtK.projectIdeal(pw) ?: return@mapNotNull null
                val u2Clean = virtK.projectWorld(pw, truePose21) ?: return@mapNotNull null
                if (u1.x !in 6.0..(imgW - 6.0) || u1.y !in 6.0..(imgH - 6.0)) return@mapNotNull null
                if (u2Clean.x !in 6.0..(imgW - 6.0) || u2Clean.y !in 6.0..(imgH - 6.0)) return@mapNotNull null
                val u2 = Vec2(
                    u2Clean.x + rng.nextGaussian() * noiseStdPx,
                    u2Clean.y + rng.nextGaussian() * noiseStdPx
                )
                Triple(pw, u1, u2)
            }
            if (triples.size < 8) return@withContext null
            val p1 = triples.map { it.second }
            val p2 = triples.map { it.third }
            val gt = triples.map { it.first }

            val normF = EpipolarGeometry.solveFundamental8Point(p1, p2, normalize = true)
            val rawF = EpipolarGeometry.solveFundamental8Point(p1, p2, normalize = false)
            val e = normF?.let { EpipolarGeometry.essentialFromFundamental(it.f, virtK) }
            val decomp = e?.let { EpipolarGeometry.decomposeEssentialAndCheirality(it, p1.zip(p2), virtK) }

            var rotErr = Double.NaN
            var transErr = Double.NaN
            var rms3d = Double.NaN
            if (decomp != null && truePose21.translation.norm() > 1e-4) {
                rotErr = (decomp.bestPose21.rotation.inverse() * truePose21.rotation).log().norm() * 180.0 / PI
                val tCos = (decomp.bestPose21.translation.normalized() dot truePose21.translation.normalized()).coerceIn(-1.0, 1.0)
                transErr = acos(tCos) * 180.0 / PI

                // Align monocular unit baseline scale to true baseline for 3D accuracy readout
                val trueB = truePose21.translation.norm()
                var sq = 0.0
                var cnt = 0
                for (i in triples.indices) {
                    val tri = EpipolarGeometry.triangulatePointDlt(p1[i], p2[i], decomp.bestPose21, virtK) ?: continue
                    sq += (tri.pointCam1 * trueB - gt[i]).normSq()
                    cnt++
                }
                if (cnt > 0) rms3d = sqrt(sq / cnt)
            }

            SandboxSolvedState(p1, p2, gt, normF, rawF, decomp, rotErr, transErr, rms3d)
        }
    }

    // Selected query point in Left Image (snap to nearest landmark within 22px for crisp correspondence inspection)
    val queryPx1 = remember(queryLeftNorm, solved) {
        val raw = Vec2(queryLeftNorm.x * imgW, queryLeftNorm.y * imgH)
        val s = solved ?: return@remember raw to -1
        var bestIdx = -1
        var bestD = 22.0
        s.pts1.forEachIndexed { idx, p ->
            val d = (p - raw).norm()
            if (d < bestD) { bestD = d; bestIdx = idx }
        }
        if (bestIdx >= 0) s.pts1[bestIdx] to bestIdx else raw to -1
    }

    val sandboxSceneState = remember(solved, queryPx1, displayMode, truePose21) {
        val s = solved
        val decomp = s?.decomp
        if (displayMode == SandboxDisplayMode.SCENE_3D && decomp != null) {
            val trueB = truePose21.translation.norm().coerceAtLeast(0.1)
            val poseScaled = SE3(decomp.bestPose21.rotation, decomp.bestPose21.translation * trueB)
            val triScaled = decomp.validPoints.map { it.pointCam1 * trueB }
            val hiPt = if (queryPx1.second in s.groundTruth3d.indices) {
                EpipolarGeometry.triangulatePointDlt(s.pts1[queryPx1.second], s.pts2[queryPx1.second], poseScaled, virtK)?.pointCam1
            } else null

            buildStereoGlScene(
                k = virtK,
                pose21 = poseScaled,
                triPointsCam1 = triScaled,
                groundTruthCam1 = s.groundTruth3d,
                highlightedPointCam1 = hiPt
            )
        } else {
            SceneState()
        }
    }

    Column(
        modifier = Modifier
            .fillMaxSize()
            .padding(horizontal = 14.dp, vertical = 10.dp),
        verticalArrangement = Arrangement.spacedBy(10.dp)
    ) {
        // Dual Epipolar vs 3D Scene Segmented Toggle (pinned)
        Row(
            modifier = Modifier
                .fillMaxWidth()
                .clip(RoundedCornerShape(10.dp))
                .background(LabColors.Surface)
                .border(1.dp, LabColors.Border, RoundedCornerShape(10.dp))
                .padding(3.dp),
            horizontalArrangement = Arrangement.spacedBy(4.dp)
        ) {
            SandboxDisplayMode.entries.forEach { m ->
                val sel = displayMode == m
                Box(
                    modifier = Modifier
                        .weight(1f)
                        .clip(RoundedCornerShape(7.dp))
                        .background(if (sel) LabColors.Accent else Color.Transparent)
                        .clickable { displayMode = m }
                        .padding(vertical = 8.dp),
                    contentAlignment = Alignment.Center
                ) {
                    Text(m.label, color = if (sel) LabColors.Background else LabColors.TextSecondary, fontSize = 12.sp, fontWeight = FontWeight.SemiBold)
                }
            }
        }

        if (displayMode == SandboxDisplayMode.DUAL_EPIPOLAR) {
            // Side-by-side Left & Right Epipolar Views
            val fMat = solved?.normF?.f
            val epipoles = remember(fMat) { fMat?.let { EpipolarGeometry.epipoles(it) } }
            val dash = remember { PathEffect.dashPathEffect(floatArrayOf(8f, 6f), 0f) }

            Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                // LEFT VIEW (Interactive Tap & Drag Target)
                Box(
                    modifier = Modifier
                        .weight(1f)
                        .aspectRatio(imgW.toFloat() / imgH.toFloat())
                        .clip(RoundedCornerShape(12.dp))
                        .background(LabColors.Background)
                        .border(1.dp, LabColors.Accent.copy(alpha = 0.7f), RoundedCornerShape(12.dp))
                        .pointerInput(Unit) {
                            detectTapGestures { offset ->
                                if (size.width > 0 && size.height > 0) {
                                    queryLeftNorm = Vec2(
                                        (offset.x / size.width.toDouble()).coerceIn(0.04, 0.96),
                                        (offset.y / size.height.toDouble()).coerceIn(0.04, 0.96)
                                    )
                                }
                            }
                        }
                        .pointerInput(Unit) {
                            detectDragGestures { change, _ ->
                                change.consume()
                                if (size.width > 0 && size.height > 0) {
                                    val pos = change.position
                                    queryLeftNorm = Vec2(
                                        (pos.x / size.width.toDouble()).coerceIn(0.04, 0.96),
                                        (pos.y / size.height.toDouble()).coerceIn(0.04, 0.96)
                                    )
                                }
                            }
                        }
                ) {
                    Canvas(modifier = Modifier.fillMaxSize()) {
                        val sx = size.width / imgW.toFloat()
                        val sy = size.height / imgH.toFloat()
                        val s = solved

                        // Draw landmarks color-coded by depth (foreground cyan, mid amber, back slate)
                        s?.pts1?.forEachIndexed { idx, p ->
                            val z = s.groundTruth3d[idx].z
                            val col = when {
                                z < 3.3 -> LabColors.Accent
                                z < 4.7 -> LabColors.Accel
                                else -> LabColors.TextSecondary
                            }
                            drawCircle(col, radius = if (idx == queryPx1.second) 6.5f else 3.8f, center = Offset((p.x * sx).toFloat(), (p.y * sy).toFloat()))
                        }

                        // Conjugate epipolar line l1 = F^T u2 if snapped to a landmark
                        if (fMat != null && s != null && queryPx1.second >= 0) {
                            val l1 = EpipolarGeometry.epipolarLineIn1(fMat, s.pts2[queryPx1.second])
                            EpipolarGeometry.clipLineToRect(l1, imgW.toDouble(), imgH.toDouble())?.let { (a, b) ->
                                drawLine(
                                    LabColors.Success.copy(alpha = 0.7f),
                                    Offset((a.x * sx).toFloat(), (a.y * sy).toFloat()),
                                    Offset((b.x * sx).toFloat(), (b.y * sy).toFloat()),
                                    strokeWidth = 2f,
                                    pathEffect = dash
                                )
                            }
                        }

                        // Epipole e1 (FOE if inside frame!)
                        epipoles?.first?.let { e1 ->
                            if (e1.x in 0.0..imgW.toDouble() && e1.y in 0.0..imgH.toDouble()) {
                                val eo = Offset((e1.x * sx).toFloat(), (e1.y * sy).toFloat())
                                drawCircle(LabColors.Danger, radius = 6f, center = eo, style = Stroke(2.5f))
                                drawCircle(LabColors.Danger, radius = 2.5f, center = eo)
                            }
                        }

                        // Active query crosshair
                        val q = queryPx1.first
                        val qo = Offset((q.x * sx).toFloat(), (q.y * sy).toFloat())
                        drawCircle(LabColors.Success, radius = 9f, center = qo, style = Stroke(2.5f))
                    }
                    Text(
                        "View 1 (Tap/Drag u₁)",
                        color = LabColors.Accent, fontSize = 9.5.sp, fontWeight = FontWeight.Bold,
                        modifier = Modifier.align(Alignment.TopStart).padding(6.dp)
                            .background(LabColors.Background.copy(alpha = 0.78f), RoundedCornerShape(5.dp))
                            .padding(horizontal = 5.dp, vertical = 2.dp)
                    )
                }

                // RIGHT VIEW (Shows live epipolar line l2 = F * u1 + matching point u2 + epipole e2)
                Box(
                    modifier = Modifier
                        .weight(1f)
                        .aspectRatio(imgW.toFloat() / imgH.toFloat())
                        .clip(RoundedCornerShape(12.dp))
                        .background(LabColors.Background)
                        .border(1.dp, LabColors.Accel.copy(alpha = 0.7f), RoundedCornerShape(12.dp))
                ) {
                    Canvas(modifier = Modifier.fillMaxSize()) {
                        val sx = size.width / imgW.toFloat()
                        val sy = size.height / imgH.toFloat()
                        val s = solved

                        s?.pts2?.forEachIndexed { idx, p ->
                            val z = s.groundTruth3d[idx].z
                            val col = when {
                                z < 3.3 -> LabColors.Accent
                                z < 4.7 -> LabColors.Accel
                                else -> LabColors.TextSecondary
                            }
                            drawCircle(col, radius = if (idx == queryPx1.second) 6.5f else 3.8f, center = Offset((p.x * sx).toFloat(), (p.y * sy).toFloat()))
                        }

                        // Live epipolar line l2 = F * u1
                        if (fMat != null) {
                            val l2 = EpipolarGeometry.epipolarLineIn2(fMat, queryPx1.first)
                            EpipolarGeometry.clipLineToRect(l2, imgW.toDouble(), imgH.toDouble())?.let { (a, b) ->
                                drawLine(
                                    LabColors.Success,
                                    Offset((a.x * sx).toFloat(), (a.y * sy).toFloat()),
                                    Offset((b.x * sx).toFloat(), (b.y * sy).toFloat()),
                                    strokeWidth = 3f
                                )
                            }
                        }

                        // Matching point ring in Right View
                        if (s != null && queryPx1.second >= 0) {
                            val m = s.pts2[queryPx1.second]
                            drawCircle(LabColors.Accel, radius = 9f, center = Offset((m.x * sx).toFloat(), (m.y * sy).toFloat()), style = Stroke(2.5f))
                        }

                        // Epipole e2 (Focus of Expansion when moving forward!)
                        epipoles?.second?.let { e2 ->
                            if (e2.x in 0.0..imgW.toDouble() && e2.y in 0.0..imgH.toDouble()) {
                                val eo = Offset((e2.x * sx).toFloat(), (e2.y * sy).toFloat())
                                drawCircle(LabColors.Danger, radius = 7f, center = eo, style = Stroke(2.5f))
                                drawCircle(LabColors.Danger, radius = 2.5f, center = eo)
                            }
                        }
                    }
                    Text(
                        "View 2 (l₂ = Fu₁)",
                        color = LabColors.Accel, fontSize = 9.5.sp, fontWeight = FontWeight.Bold,
                        modifier = Modifier.align(Alignment.TopStart).padding(6.dp)
                            .background(LabColors.Background.copy(alpha = 0.78f), RoundedCornerShape(5.dp))
                            .padding(horizontal = 5.dp, vertical = 2.dp)
                    )
                }
            }
        } else {
            // Orbitable 3D OpenGL Stereo Scene pinned outside verticalScroll
            ViewportOverlayContainer(height = 265.dp) {
                Viewport3D(renderer = renderer, sceneState = sandboxSceneState, modifier = Modifier.fillMaxSize())
                Row(
                    modifier = Modifier
                        .align(Alignment.BottomStart)
                        .padding(8.dp)
                        .background(LabColors.Background.copy(alpha = 0.80f), RoundedCornerShape(8.dp))
                        .padding(horizontal = 8.dp, vertical = 4.dp),
                    horizontalArrangement = Arrangement.spacedBy(8.dp)
                ) {
                    Text("□ Cam 1", color = LabColors.Accent, fontSize = 10.sp, fontWeight = FontWeight.Bold)
                    Text("□ Cam 2", color = LabColors.Accel, fontSize = 10.sp, fontWeight = FontWeight.Bold)
                    Text("● DLT 3D", color = LabColors.Success, fontSize = 10.sp, fontWeight = FontWeight.Bold)
                    Text("─ B = −Rᵀt", color = LabColors.Danger, fontSize = 10.sp, fontWeight = FontWeight.Bold)
                }
            }
        }

        Column(
            modifier = Modifier
                .weight(1f)
                .verticalScroll(rememberScrollState()),
            verticalArrangement = Arrangement.spacedBy(10.dp)
        ) {

        LatexFormulaCard(
            latex = """\tilde{\mathbf{u}}_2^\top F \tilde{\mathbf{u}}_1 = 0, \quad E = K^\top F K = [\mathbf{t}]_\times R, \quad \mathbf{l}_2 = F\tilde{\mathbf{u}}_1""",
            accentHex = "#38BDF8"
        )

        // Diagnostics & 4-Fold Cheirality Vote Card
        val s = solved
        Column(
            modifier = Modifier
                .fillMaxWidth()
                .background(LabColors.Surface, RoundedCornerShape(14.dp))
                .border(1.dp, LabColors.Border, RoundedCornerShape(14.dp))
                .padding(14.dp),
            verticalArrangement = Arrangement.spacedBy(8.dp)
        ) {
            if (baselineX < 0.05f && kotlin.math.abs(baselineZ) < 0.05f) {
                Text(
                    "DEGENERATE BASELINE (B ≈ 0): Pure rotation gives 0° parallax — E = [t]_×R collapses to zero!",
                    color = LabColors.Danger,
                    fontSize = 11.5.sp,
                    fontWeight = FontWeight.Bold,
                    modifier = Modifier.fillMaxWidth().background(LabColors.Danger.copy(alpha = 0.12f), RoundedCornerShape(8.dp)).padding(8.dp)
                )
            } else if (s != null && s.decomp != null) {
                Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.SpaceBetween) {
                    StatCell9("Rot Err", "${"%.2f".format(s.rotErrDeg)}°", LabColors.Accent)
                    StatCell9("t̂ Dir Err", "${"%.2f".format(s.transErrDeg)}°", LabColors.Accel)
                    StatCell9("Parallax α", "${"%.1f".format(s.decomp.medianParallaxDeg)}°", LabColors.Success)
                    StatCell9("3D RMS", "${"%.3f".format(s.rms3dScaleAligned)}", LabColors.Gyro)
                }

                // 4-Fold Cheirality Disambiguation Bar
                CheiralityVoteStrip(candidates = s.decomp.candidates, bestIndex = s.decomp.bestIndex)

                // Hartley Conditioning Comparison
                Column(
                    modifier = Modifier
                        .fillMaxWidth()
                        .background(LabColors.Background, RoundedCornerShape(8.dp))
                        .border(1.dp, LabColors.Border, RoundedCornerShape(8.dp))
                        .padding(8.dp),
                    verticalArrangement = Arrangement.spacedBy(2.dp)
                ) {
                    Text(
                        "8-Pt Normalized κ = ${"%.1f".format(s.normF?.conditionNumber ?: 0.0)}  •  Epi RMS = ${"%.2f".format(s.normF?.rmsEpipolarDistPx ?: 0.0)} px",
                        color = LabColors.Success, fontSize = 10.5.sp, fontFamily = FontFamily.Monospace
                    )
                    Text(
                        "8-Pt Raw Pixel κ  = ${"%.2e".format(s.rawF?.conditionNumber ?: 0.0)}  (ill-conditioned!)",
                        color = LabColors.Danger, fontSize = 10.5.sp, fontFamily = FontFamily.Monospace
                    )
                }
            }
        }

        // Stereo Rig Sliders
        Column(
            modifier = Modifier
                .fillMaxWidth()
                .background(LabColors.Surface, RoundedCornerShape(14.dp))
                .border(1.dp, LabColors.Border, RoundedCornerShape(14.dp))
                .padding(14.dp),
            verticalArrangement = Arrangement.spacedBy(6.dp)
        ) {
            Text("Stereo Rig Geometry & Noise", color = LabColors.Accent, fontSize = 12.sp, fontWeight = FontWeight.Bold)
            LabeledSlider9("Lateral Baseline Bₓ", "${"%.2f".format(baselineX)} m", baselineX, 0.0f..1.4f, LabColors.Accent, onBaselineXChange)
            LabeledSlider9("Forward Motion B_z (FOE!)", "${"%+.2f".format(baselineZ)} m", baselineZ, -0.4f..1.1f, LabColors.Danger, onBaselineZChange)
            LabeledSlider9("Camera 2 Yaw (Toe-in)", "${"%+.0f".format(yawToeInDeg)}°", yawToeInDeg, -26f..10f, LabColors.Accel, onYawChange)
            LabeledSlider9("Pixel Match Noise σ", "${"%.2f".format(noiseStdPx)} px", noiseStdPx, 0f..1.5f, LabColors.Gyro, onNoiseChange)
        }
        Spacer(modifier = Modifier.height(14.dp))
        }
    }
}

// =================================================================================================
// TAB 3: LIVE STEREO 3D SfM LAB (CAMERA2 + 8-PT RANSAC + OPENGL 3D POINT CLOUD)
// =================================================================================================

@Composable
private fun LiveStereoSfmLab(
    renderer: GlSceneRenderer,
    controller: Camera2Controller,
    hasPermission: Boolean,
    onRequestPermission: () -> Unit
) {
    val lifecycleOwner = LocalLifecycleOwner.current
    val scope = rememberCoroutineScope()
    LaunchedEffect(controller) {
        controller.ensureProfileLoaded()
    }
    val profile by controller.profileState.collectAsState()
    val isStreaming by remember(controller) {
        controller.telemetry.map { it.streaming }.distinctUntilChanged()
    }.collectAsState(initial = false)

    var textureViewRef by remember { mutableStateOf<TextureView?>(null) }
    var surfaceTexRef by remember { mutableStateOf<SurfaceTexture?>(null) }

    val capW = 300
    val capH = 400
    val factoryK = remember(profile) { profile.intrinsicsForDisplay(capW, capH) }

    var view1Bmp by remember { mutableStateOf<Bitmap?>(null) }
    var view1Gray by remember { mutableStateOf<GrayImage?>(null) }
    var view1Feats by remember { mutableStateOf<List<Vec2>>(emptyList()) }

    var stereoResult by remember { mutableStateOf<LiveStereoResult?>(null) }
    var resultMode by remember { mutableStateOf(LiveStereoDisplayMode.EPIPOLAR_LINES) }
    var tappedLeftNorm by remember { mutableStateOf<Vec2?>(null) }
    var isProcessing by remember { mutableStateOf(false) }
    var statusMsg by remember { mutableStateOf<String?>(null) }

    val shouldStreamCamera = hasPermission && stereoResult == null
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

    val liveSceneState = remember(stereoResult, resultMode, factoryK) {
        val sr = stereoResult
        if (sr != null && resultMode == LiveStereoDisplayMode.CLOUD_3D) {
            buildStereoGlScene(
                k = factoryK,
                pose21 = sr.decomp.bestPose21,
                triPointsCam1 = sr.decomp.validPoints.map { it.pointCam1 }
            )
        } else {
            SceneState()
        }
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
                    "Grant camera access to capture two sidestepped views of a 3D scene, compute the Fundamental/Essential matrix via 8-point RANSAC, inspect live epipolar lines, and orbit a triangulated 3D point cloud.",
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

    if (stereoResult == null) {
        Column(
            modifier = Modifier
                .fillMaxSize()
                .verticalScroll(rememberScrollState())
                .padding(horizontal = 14.dp, vertical = 10.dp),
            verticalArrangement = Arrangement.spacedBy(10.dp)
        ) {
            // LIVE CAMERA CAPTURE (STEP 1: LEFT, STEP 2: SIDESTEP RIGHT)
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
                Text(
                    text = if (view1Gray == null) {
                        "Step 1: Aim at a 3D textured scene (desk/room) & Capture View 1"
                    } else {
                        "Step 2: Sidestep 15–30 cm sideways (same target!) & Capture View 2"
                    },
                    color = LabColors.TextPrimary,
                    fontSize = 11.sp,
                    modifier = Modifier
                        .align(Alignment.TopStart)
                        .padding(10.dp)
                        .background(LabColors.Background.copy(alpha = 0.82f), RoundedCornerShape(8.dp))
                        .padding(horizontal = 8.dp, vertical = 4.dp)
                )
            }

            Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                Button(
                    onClick = {
                        val tv = textureViewRef ?: return@Button
                        val bmp = tv.getBitmap(capW, capH) ?: return@Button
                        isProcessing = true
                        statusMsg = "Detecting Shi-Tomasi corners in View 1..."
                        scope.launch {
                            try {
                                val (gray, feats) = withContext(Dispatchers.Default) {
                                    val px = IntArray(capW * capH)
                                    bmp.getPixels(px, 0, capW, 0, 0, capW, capH)
                                    val g = GrayImage.fromArgbPixels(px, capW, capH)
                                    val f = ImageFeatures.detectShiTomasiCorners(g, maxCorners = 260, minDistance = 9)
                                    g to f
                                }
                                view1Bmp = bmp
                                view1Gray = gray
                                view1Feats = feats
                                statusMsg = "View 1 captured (${feats.size} corners). Sidestep 15–30 cm sideways, then tap Capture View 2!"
                            } finally {
                                isProcessing = false
                            }
                        }
                    },
                    enabled = isStreaming && !isProcessing,
                    modifier = Modifier.weight(1f),
                    shape = RoundedCornerShape(10.dp),
                    colors = ButtonDefaults.buttonColors(
                        containerColor = if (view1Gray == null) LabColors.Accent else LabColors.Surface,
                        contentColor = if (view1Gray == null) LabColors.Background else LabColors.Accent
                    )
                ) {
                    Text(if (view1Gray == null) "1. Capture View 1" else "Retake View 1", fontSize = 12.sp, fontWeight = FontWeight.Bold)
                }

                Button(
                    onClick = {
                        val tv = textureViewRef ?: return@Button
                        val g1 = view1Gray ?: return@Button
                        val b1 = view1Bmp ?: return@Button
                        val f1 = view1Feats
                        val b2 = tv.getBitmap(capW, capH) ?: return@Button
                        isProcessing = true
                        statusMsg = "Matching ZNCC, running 8-Pt RANSAC & DLT Triangulation..."
                        scope.launch {
                            try {
                                val outcome = withContext(Dispatchers.Default) {
                                    val px = IntArray(capW * capH)
                                    b2.getPixels(px, 0, capW, 0, 0, capW, capH)
                                    val g2 = GrayImage.fromArgbPixels(px, capW, capH)
                                    val f2 = ImageFeatures.detectShiTomasiCorners(g2, maxCorners = 260, minDistance = 9)
                                    val matches = ImageFeatures.matchFeaturesZncc(g1, f1, g2, f2, maxDispPx = 125.0, minZncc = 0.70)
                                    val ransac = EpipolarGeometry.estimateFundamentalRansac(matches, sampsonThreshPx = 2.5, maxIters = 500)
                                    val decomp = ransac?.let { r ->
                                        val e = EpipolarGeometry.essentialFromFundamental(r.f, factoryK)
                                        EpipolarGeometry.decomposeEssentialAndCheirality(e, r.inliers, factoryK)
                                    }
                                    Triple(matches.size, ransac, decomp)
                                }
                                val (matchCount, ransac, decomp) = outcome
                                if (ransac != null && decomp != null && ransac.inliers.size >= 12) {
                                    stereoResult = LiveStereoResult(b1, b2, ransac, decomp, matchCount)
                                    tappedLeftNorm = ransac.inliers.firstOrNull()?.first?.let { Vec2(it.x / capW, it.y / capH) }
                                    resultMode = LiveStereoDisplayMode.EPIPOLAR_LINES
                                    controller.stop()
                                    statusMsg = null
                                } else {
                                    b2.recycle()
                                    statusMsg = "Found $matchCount matches (${ransac?.inliers?.size ?: 0} RANSAC inliers). Try a smaller sidestep (15–25 cm) aiming at the same textured objects."
                                }
                            } finally {
                                isProcessing = false
                            }
                        }
                    },
                    enabled = isStreaming && view1Gray != null && !isProcessing,
                    modifier = Modifier.weight(1.1f),
                    shape = RoundedCornerShape(10.dp),
                    colors = ButtonDefaults.buttonColors(containerColor = LabColors.Success, contentColor = LabColors.Background)
                ) {
                    Text("2. Capture View 2", fontSize = 12.sp, fontWeight = FontWeight.Bold)
                }
            }

            statusMsg?.let { msg ->
                Text(
                    text = msg,
                    color = LabColors.TextSecondary,
                    fontSize = 11.5.sp,
                    modifier = Modifier
                        .fillMaxWidth()
                        .background(LabColors.Surface, RoundedCornerShape(10.dp))
                        .border(1.dp, LabColors.Border, RoundedCornerShape(10.dp))
                        .padding(10.dp)
                )
            }
            Spacer(modifier = Modifier.height(14.dp))
        }
    } else {
        // RECONSTRUCTED TWO-VIEW STEREO EXPLORER (Viewport3D pinned outside verticalScroll!)
        val sr = stereoResult!!
        val bmp1Img = remember(sr.bmp1) { sr.bmp1.asImageBitmap() }
        val bmp2Img = remember(sr.bmp2) { sr.bmp2.asImageBitmap() }

        Column(
            modifier = Modifier
                .fillMaxSize()
                .padding(horizontal = 14.dp, vertical = 10.dp),
            verticalArrangement = Arrangement.spacedBy(10.dp)
        ) {
            Row(
                modifier = Modifier
                    .fillMaxWidth()
                    .clip(RoundedCornerShape(10.dp))
                    .background(LabColors.Surface)
                    .border(1.dp, LabColors.Border, RoundedCornerShape(10.dp))
                    .padding(3.dp),
                horizontalArrangement = Arrangement.spacedBy(4.dp)
            ) {
                LiveStereoDisplayMode.entries.forEach { m ->
                    val sel = resultMode == m
                    Box(
                        modifier = Modifier
                            .weight(1f)
                            .clip(RoundedCornerShape(7.dp))
                            .background(if (sel) LabColors.Accent else Color.Transparent)
                            .clickable { resultMode = m }
                            .padding(vertical = 8.dp),
                        contentAlignment = Alignment.Center
                    ) {
                        Text(m.label, color = if (sel) LabColors.Background else LabColors.TextSecondary, fontSize = 12.sp, fontWeight = FontWeight.SemiBold)
                    }
                }
            }

            if (resultMode == LiveStereoDisplayMode.EPIPOLAR_LINES) {
                val queryPx = remember(tappedLeftNorm, sr) {
                    val norm = tappedLeftNorm ?: return@remember null
                    val raw = Vec2(norm.x * capW, norm.y * capH)
                    var bestIdx = -1
                    var bestD = 18.0
                    sr.ransac.inliers.forEachIndexed { idx, (p1, _) ->
                        val d = hypot(p1.x - raw.x, p1.y - raw.y)
                        if (d < bestD) { bestD = d; bestIdx = idx }
                    }
                    if (bestIdx >= 0) sr.ransac.inliers[bestIdx].first to bestIdx else raw to -1
                }

                Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                    // Photo 1 (Tap or drag anywhere to sweep epipolar line across Photo 2!)
                    Box(
                        modifier = Modifier
                            .weight(1f)
                            .aspectRatio(3f / 4f)
                            .clip(RoundedCornerShape(12.dp))
                            .border(1.dp, LabColors.Accent.copy(alpha = 0.7f), RoundedCornerShape(12.dp))
                            .pointerInput(Unit) {
                                detectTapGestures { off ->
                                    if (size.width > 0 && size.height > 0) {
                                        tappedLeftNorm = Vec2(
                                            (off.x / size.width.toDouble()).coerceIn(0.03, 0.97),
                                            (off.y / size.height.toDouble()).coerceIn(0.03, 0.97)
                                        )
                                    }
                                }
                            }
                            .pointerInput(Unit) {
                                detectDragGestures { change, _ ->
                                    change.consume()
                                    if (size.width > 0 && size.height > 0) {
                                        val off = change.position
                                        tappedLeftNorm = Vec2(
                                            (off.x / size.width.toDouble()).coerceIn(0.03, 0.97),
                                            (off.y / size.height.toDouble()).coerceIn(0.03, 0.97)
                                        )
                                    }
                                }
                            }
                    ) {
                        Image(bitmap = bmp1Img, contentDescription = "View 1", contentScale = ContentScale.FillBounds, modifier = Modifier.fillMaxSize())
                        Canvas(modifier = Modifier.fillMaxSize()) {
                            val sx = size.width / capW.toFloat()
                            val sy = size.height / capH.toFloat()
                            sr.ransac.inliers.forEachIndexed { idx, (p1, _) ->
                                val isSel = queryPx?.second == idx
                                drawCircle(if (isSel) LabColors.Accel else LabColors.Accent.copy(alpha = 0.75f), radius = if (isSel) 6f else 3f, center = Offset((p1.x * sx).toFloat(), (p1.y * sy).toFloat()))
                            }
                            queryPx?.first?.let { q ->
                                drawCircle(LabColors.Success, radius = 9f, center = Offset((q.x * sx).toFloat(), (q.y * sy).toFloat()), style = Stroke(2.6f))
                            }
                        }
                        Text(
                            "Tap/Drag Photo 1",
                            color = LabColors.Accent, fontSize = 9.5.sp, fontWeight = FontWeight.Bold,
                            modifier = Modifier.align(Alignment.TopStart).padding(6.dp)
                                .background(LabColors.Background.copy(alpha = 0.8f), RoundedCornerShape(5.dp))
                                .padding(horizontal = 5.dp, vertical = 2.dp)
                        )
                    }

                    // Photo 2 (Draws live epipolar line l2 = F * u1!)
                    Box(
                        modifier = Modifier
                            .weight(1f)
                            .aspectRatio(3f / 4f)
                            .clip(RoundedCornerShape(12.dp))
                            .border(1.dp, LabColors.Accel.copy(alpha = 0.7f), RoundedCornerShape(12.dp))
                    ) {
                        Image(bitmap = bmp2Img, contentDescription = "View 2", contentScale = ContentScale.FillBounds, modifier = Modifier.fillMaxSize())
                        Canvas(modifier = Modifier.fillMaxSize()) {
                            val sx = size.width / capW.toFloat()
                            val sy = size.height / capH.toFloat()
                            sr.ransac.inliers.forEachIndexed { idx, (_, p2) ->
                                val isSel = queryPx?.second == idx
                                drawCircle(if (isSel) LabColors.Accel else LabColors.Accel.copy(alpha = 0.65f), radius = if (isSel) 6f else 3f, center = Offset((p2.x * sx).toFloat(), (p2.y * sy).toFloat()))
                            }
                            queryPx?.first?.let { q ->
                                val l2 = EpipolarGeometry.epipolarLineIn2(sr.ransac.f, q)
                                EpipolarGeometry.clipLineToRect(l2, capW.toDouble(), capH.toDouble())?.let { (a, b) ->
                                    drawLine(
                                        LabColors.Success,
                                        Offset((a.x * sx).toFloat(), (a.y * sy).toFloat()),
                                        Offset((b.x * sx).toFloat(), (b.y * sy).toFloat()),
                                        strokeWidth = 3.2f
                                    )
                                }
                            }
                            if (queryPx != null && queryPx.second >= 0) {
                                val m = sr.ransac.inliers[queryPx.second].second
                                drawCircle(LabColors.Accel, radius = 9f, center = Offset((m.x * sx).toFloat(), (m.y * sy).toFloat()), style = Stroke(2.6f))
                            }
                        }
                        Text(
                            "Photo 2 (l₂ = Fu₁)",
                            color = LabColors.Accel, fontSize = 9.5.sp, fontWeight = FontWeight.Bold,
                            modifier = Modifier.align(Alignment.TopStart).padding(6.dp)
                                .background(LabColors.Background.copy(alpha = 0.8f), RoundedCornerShape(5.dp))
                                .padding(horizontal = 5.dp, vertical = 2.dp)
                        )
                    }
                }
            } else {
                // Interactive OpenGL 3D Point Cloud pinned outside verticalScroll!
                ViewportOverlayContainer(height = 290.dp) {
                    Viewport3D(renderer = renderer, sceneState = liveSceneState, modifier = Modifier.fillMaxSize())
                    Row(
                        modifier = Modifier
                            .align(Alignment.BottomStart)
                            .padding(8.dp)
                            .background(LabColors.Background.copy(alpha = 0.82f), RoundedCornerShape(8.dp))
                            .padding(horizontal = 8.dp, vertical = 4.dp),
                        horizontalArrangement = Arrangement.spacedBy(8.dp)
                    ) {
                        Text("Drag to orbit", color = LabColors.TextSecondary, fontSize = 10.sp)
                        Text("${sr.decomp.validPoints.size} 3D pts", color = LabColors.Success, fontSize = 10.sp, fontWeight = FontWeight.Bold)
                        Text("□ C1/C2", color = LabColors.Accent, fontSize = 10.sp, fontWeight = FontWeight.Bold)
                    }
                }
            }

            Column(
                modifier = Modifier
                    .weight(1f)
                    .verticalScroll(rememberScrollState()),
                verticalArrangement = Arrangement.spacedBy(10.dp)
            ) {
                // Live Reconstruction Diagnostics Card
                Column(
                    modifier = Modifier
                        .fillMaxWidth()
                        .background(LabColors.Surface, RoundedCornerShape(14.dp))
                        .border(1.dp, LabColors.Border, RoundedCornerShape(14.dp))
                        .padding(14.dp),
                    verticalArrangement = Arrangement.spacedBy(8.dp)
                ) {
                    val rotDeg = sr.decomp.bestPose21.rotation.log().norm() * 180.0 / PI
                    val tHat = sr.decomp.bestPose21.translation.normalized()

                    if (sr.decomp.medianParallaxDeg < 2.0) {
                        Text(
                            "Low Parallax (α = ${"%.1f".format(sr.decomp.medianParallaxDeg)}°): Camera motion was nearly pure rotation — sidestep wider (20–30 cm) for cleaner 3D depth!",
                            color = LabColors.Accel,
                            fontSize = 11.sp,
                            fontWeight = FontWeight.SemiBold,
                            modifier = Modifier.fillMaxWidth().background(LabColors.Accel.copy(alpha = 0.12f), RoundedCornerShape(8.dp)).padding(8.dp)
                        )
                    }

                    Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.SpaceBetween) {
                        StatCell9("Inliers", "${sr.ransac.inliers.size}/${sr.totalMatches}", LabColors.Success)
                        StatCell9("Sampson", "${"%.2f".format(sr.ransac.rmsSampsonPx)} px", LabColors.Accent)
                        StatCell9("Rot θ", "${"%.1f".format(rotDeg)}°", LabColors.Accel)
                        StatCell9("Parallax α", "${"%.1f".format(sr.decomp.medianParallaxDeg)}°", LabColors.Gyro)
                    }

                    CheiralityVoteStrip(candidates = sr.decomp.candidates, bestIndex = sr.decomp.bestIndex)

                    Text(
                        text = "Unit baseline t̂ = [${"%+.2f".format(tHat.x)}, ${"%+.2f".format(tHat.y)}, ${"%+.2f".format(tHat.z)}]  (scale unobservable in monocular SfM!)",
                        color = LabColors.TextSecondary,
                        fontSize = 10.5.sp,
                        fontFamily = FontFamily.Monospace
                    )

                    OutlinedButton(
                        onClick = {
                            stereoResult = null
                            view1Bmp = null
                            view1Gray = null
                            view1Feats = emptyList()
                            tappedLeftNorm = null
                            statusMsg = null
                        },
                        modifier = Modifier.fillMaxWidth(),
                        shape = RoundedCornerShape(10.dp)
                    ) {
                        Text("Capture New Stereo Pair", fontSize = 12.sp, color = LabColors.Accent)
                    }
                }
                Spacer(modifier = Modifier.height(14.dp))
            }
        }
    }
}

@Composable
private fun CheiralityVoteStrip(candidates: List<CheiralityCandidate>, bestIndex: Int) {
    Column(verticalArrangement = Arrangement.spacedBy(4.dp)) {
        Text("4-Fold SVD Cheirality Vote (Z₁ > 0 ∧ Z₂ > 0)", color = LabColors.TextSecondary, fontSize = 10.5.sp, fontWeight = FontWeight.SemiBold)
        Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(5.dp)) {
            candidates.forEachIndexed { idx, c ->
                val win = idx == bestIndex
                Column(
                    modifier = Modifier
                        .weight(1f)
                        .clip(RoundedCornerShape(7.dp))
                        .background(if (win) LabColors.Success.copy(alpha = 0.16f) else LabColors.Background)
                        .border(1.dp, if (win) LabColors.Success else LabColors.Border, RoundedCornerShape(7.dp))
                        .padding(vertical = 5.dp),
                    horizontalAlignment = Alignment.CenterHorizontally
                ) {
                    Text(c.label, color = if (win) LabColors.Success else LabColors.TextSecondary, fontSize = 9.5.sp, fontFamily = FontFamily.Monospace, fontWeight = FontWeight.Bold)
                    Text(
                        "${c.inFrontCount}/${c.totalTested}" + if (win) " ✓" else "",
                        color = if (win) LabColors.Success else LabColors.TextSecondary,
                        fontSize = 10.sp,
                        fontFamily = FontFamily.Monospace
                    )
                }
            }
        }
    }
}

@Composable
private fun StatCell9(label: String, value: String, color: Color) {
    Column(horizontalAlignment = Alignment.CenterHorizontally) {
        Text(label, color = LabColors.TextSecondary, fontSize = 10.sp)
        Text(value, color = color, fontSize = 12.5.sp, fontFamily = FontFamily.Monospace, fontWeight = FontWeight.Bold)
    }
}

@Composable
private fun LabeledSlider9(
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
