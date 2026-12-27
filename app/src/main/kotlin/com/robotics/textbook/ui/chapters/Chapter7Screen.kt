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
import androidx.compose.material3.Switch
import androidx.compose.material3.SwitchDefaults
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.DisposableEffect
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableIntStateOf
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.rememberUpdatedState
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.PathEffect
import androidx.compose.ui.graphics.asImageBitmap
import androidx.compose.ui.graphics.drawscope.DrawScope
import androidx.compose.ui.graphics.drawscope.Stroke
import androidx.compose.ui.input.pointer.pointerInput
import androidx.compose.ui.layout.ContentScale
import androidx.compose.ui.layout.onSizeChanged
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.IntSize
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import androidx.compose.ui.viewinterop.AndroidView
import androidx.core.content.ContextCompat
import androidx.lifecycle.Lifecycle
import androidx.lifecycle.LifecycleEventObserver
import androidx.lifecycle.compose.LocalLifecycleOwner
import com.robotics.textbook.camera.Camera2Controller
import com.robotics.textbook.math.CameraIntrinsics
import com.robotics.textbook.math.HomographySolver
import com.robotics.textbook.math.Mat3
import com.robotics.textbook.math.SE3
import com.robotics.textbook.math.Vec2
import com.robotics.textbook.math.Vec3
import com.robotics.textbook.ui.components.ChapterLabShell
import com.robotics.textbook.ui.components.LatexFormulaCard
import com.robotics.textbook.ui.theme.LabColors
import com.robotics.textbook.ui.theme.LabIcons
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.flow.distinctUntilChanged
import kotlinx.coroutines.flow.map
import kotlinx.coroutines.withContext
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.acos
import kotlin.math.floor
import kotlin.math.hypot

private enum class Chapter7Tab(val label: String) {
    READ("Read"),
    SANDBOX("Sandbox"),
    RECTIFY_AR("Rectify & AR")
}

private enum class RectifyMode(val label: String) {
    AR_OVERLAY("AR 3D Cube"),
    RECTIFIED("Rectified Scan")
}

private enum class PlaneAspect(val label: String, val widthUnits: Double, val heightUnits: Double) {
    A4("A4 (1:1.41)", 1.0, 1.414),
    SQUARE("Square (1:1)", 1.0, 1.0),
    CARD("Card (1.6:1)", 1.6, 1.0)
}

private val DEFAULT_SANDBOX_CORNERS = listOf(
    Vec2(0.28, 0.30), // TL
    Vec2(0.72, 0.24), // TR
    Vec2(0.84, 0.78), // BR
    Vec2(0.16, 0.72)  // BL
)

@Composable
fun Chapter7Screen(onBack: () -> Unit) {
    val context = LocalContext.current

    var activeTab by remember { mutableStateOf(Chapter7Tab.READ) }

    // --- Tab 2: Projective Sandbox State ---
    var sandboxCorners by remember { mutableStateOf(DEFAULT_SANDBOX_CORNERS) }
    var showArCube by remember { mutableStateOf(true) }
    var showVanishing by remember { mutableStateOf(true) }

    // --- Tab 3: Camera2 Rectify & AR State ---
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
        Chapter7Tab.READ -> "Track 2 • Projective Plane P² & Normalized DLT"
        Chapter7Tab.SANDBOX -> "Drag 4 corners • Vanishing lines, Cross-Ratio & SE(3)"
        Chapter7Tab.RECTIFY_AR -> "Freeze a tilted plane • Unwarp H⁻¹ & 3D AR Cube"
    }

    ChapterLabShell(
        title = "Ch 7: Homographies & DLT",
        subtitle = subtitle,
        onBack = onBack,
        tabLabels = Chapter7Tab.entries.map { it.label },
        selectedTabIndex = activeTab.ordinal,
        onSelectTab = { activeTab = Chapter7Tab.entries[it] },
        chapter = CHAPTER_7_TEXTBOOK,
        onOpenLab = { key ->
            when (key) {
                "sandbox" -> activeTab = Chapter7Tab.SANDBOX
                "rectify_ar" -> activeTab = Chapter7Tab.RECTIFY_AR
            }
        },
        isReadTab = activeTab == Chapter7Tab.READ,
        topBarActions = {
            if (activeTab == Chapter7Tab.SANDBOX) {
                IconButton(onClick = { sandboxCorners = DEFAULT_SANDBOX_CORNERS }) {
                    Icon(LabIcons.RestartAlt, contentDescription = "Reset Quad")
                }
            }
        }
    ) {
        when (activeTab) {
            Chapter7Tab.SANDBOX -> ProjectiveSandboxView(
                cornersNorm = sandboxCorners,
                showArCube = showArCube,
                showVanishing = showVanishing,
                onCornersChange = { sandboxCorners = it },
                onToggleArCube = { showArCube = it },
                onToggleVanishing = { showVanishing = it },
                onReset = { sandboxCorners = DEFAULT_SANDBOX_CORNERS }
            )

            Chapter7Tab.RECTIFY_AR -> RectifyAndArCameraLab(
                controller = cameraController,
                hasPermission = hasCameraPerm,
                onRequestPermission = { permissionLauncher.launch(Manifest.permission.CAMERA) }
            )

            Chapter7Tab.READ -> Unit
        }
    }
}

@Composable
private fun ProjectiveSandboxView(
    cornersNorm: List<Vec2>,
    showArCube: Boolean,
    showVanishing: Boolean,
    onCornersChange: (List<Vec2>) -> Unit,
    onToggleArCube: (Boolean) -> Unit,
    onToggleVanishing: (Boolean) -> Unit,
    onReset: () -> Unit
) {
    var canvasSize by remember { mutableStateOf(IntSize(1000, 750)) }
    var activeHandleIdx by remember { mutableIntStateOf(-1) }

    val w = canvasSize.width.coerceAtLeast(100).toDouble()
    val hPx = canvasSize.height.coerceAtLeast(100).toDouble()

    // Metric unit-square plane corners centered at (0, 0) on Z_W = 0
    val planeCorners = remember {
        listOf(Vec2(-0.5, -0.5), Vec2(0.5, -0.5), Vec2(0.5, 0.5), Vec2(-0.5, 0.5))
    }
    val quadPx = cornersNorm.map { Vec2(it.x * w, it.y * hPx) }

    val normRes = remember(quadPx) { HomographySolver.solveDlt(planeCorners, quadPx, normalize = true) }
    val rawRes = remember(quadPx) { HomographySolver.solveDlt(planeCorners, quadPx, normalize = false) }
    val virtualK = remember(w, hPx) {
        CameraIntrinsics.fromFocalMm(28.0, 36.0, 36.0 * (hPx / w), w.toInt(), hPx.toInt())
    }
    val poseEst = remember(normRes, virtualK) {
        normRes?.let { HomographySolver.decomposePlanarPose(it.h, virtualK) }
    }

    // 4 collinear points on bottom edge y = +0.5: t in {-0.5, -0.25, 0.0, +0.5}
    // Ideal CR(A, B; C, D) = (0.5 * 0.75) / (1.0 * 0.25) = 1.5000!
    // Ideal length ratio |AB| / |BC| = 0.25 / 0.25 = 1.000
    val crPts = remember(normRes) {
        val hMat = normRes?.h ?: return@remember null
        val src = listOf(Vec2(-0.5, 0.5), Vec2(-0.25, 0.5), Vec2(0.0, 0.5), Vec2(0.5, 0.5))
        src.mapNotNull { HomographySolver.apply(hMat, it) }.takeIf { it.size == 4 }
    }
    val crVal = crPts?.let { HomographySolver.crossRatio(it[0], it[1], it[2], it[3]) } ?: 1.5
    val lenRatio = crPts?.let {
        val ab = (it[1] - it[0]).norm()
        val bc = (it[2] - it[1]).norm().coerceAtLeast(1e-6)
        ab / bc
    } ?: 1.0

    val latestCorners by rememberUpdatedState(cornersNorm)
    val latestOnCornersChange by rememberUpdatedState(onCornersChange)

    Column(
        modifier = Modifier
            .fillMaxSize()
            .verticalScroll(rememberScrollState())
            .padding(horizontal = 14.dp, vertical = 10.dp),
        verticalArrangement = Arrangement.spacedBy(10.dp)
    ) {
        // Interactive Draggable Quad Canvas
        Box(
            modifier = Modifier
                .fillMaxWidth()
                .height(310.dp)
                .clip(RoundedCornerShape(16.dp))
                .background(LabColors.Background)
                .border(1.dp, LabColors.Border, RoundedCornerShape(16.dp))
                .onSizeChanged { canvasSize = it }
                .pointerInput(Unit) {
                    detectDragGestures(
                        onDragStart = { start ->
                            val pts = latestCorners.map { Offset((it.x * size.width).toFloat(), (it.y * size.height).toFloat()) }
                            var bestIdx = -1
                            var bestDist = 110f
                            pts.forEachIndexed { idx, pt ->
                                val d = hypot(pt.x - start.x, pt.y - start.y)
                                if (d < bestDist) {
                                    bestDist = d
                                    bestIdx = idx
                                }
                            }
                            activeHandleIdx = bestIdx
                        },
                        onDragEnd = { activeHandleIdx = -1 },
                        onDragCancel = { activeHandleIdx = -1 },
                        onDrag = { change, dragAmount ->
                            val idx = activeHandleIdx
                            if (idx in 0..3 && size.width > 0 && size.height > 0) {
                                change.consume()
                                val curList = latestCorners
                                val cur = curList[idx]
                                val nx = (cur.x + dragAmount.x / size.width).coerceIn(0.05, 0.95)
                                val ny = (cur.y + dragAmount.y / size.height).coerceIn(0.05, 0.95)
                                val updated = curList.toMutableList()
                                updated[idx] = Vec2(nx, ny)
                                latestOnCornersChange(updated)
                            }
                        }
                    )
                }
        ) {
            Canvas(modifier = Modifier.fillMaxSize()) {
                val hMat = normRes?.h ?: return@Canvas
                val dash = PathEffect.dashPathEffect(floatArrayOf(10f, 8f), 0f)

                // 1. Projective 6x6 grid warped by H
                val steps = 6
                for (i in 0..steps) {
                    val t = -0.5 + i.toDouble() / steps
                    val a = HomographySolver.apply(hMat, Vec2(t, -0.5))
                    val b = HomographySolver.apply(hMat, Vec2(t, 0.5))
                    if (a != null && b != null) {
                        drawLine(
                            color = LabColors.Accent.copy(alpha = if (i == 0 || i == steps) 0.95f else 0.38f),
                            start = Offset(a.x.toFloat(), a.y.toFloat()),
                            end = Offset(b.x.toFloat(), b.y.toFloat()),
                            strokeWidth = if (i == 0 || i == steps) 3.2f else 1.5f
                        )
                    }
                    val c = HomographySolver.apply(hMat, Vec2(-0.5, t))
                    val d = HomographySolver.apply(hMat, Vec2(0.5, t))
                    if (c != null && d != null) {
                        drawLine(
                            color = LabColors.Accent.copy(alpha = if (i == 0 || i == steps) 0.95f else 0.38f),
                            start = Offset(c.x.toFloat(), c.y.toFloat()),
                            end = Offset(d.x.toFloat(), d.y.toFloat()),
                            strokeWidth = if (i == 0 || i == steps) 3.2f else 1.5f
                        )
                    }
                }

                // 2. Vanishing Points v1, v2 & Vanishing Line l_infinity
                if (showVanishing) {
                    val vHoriz = HomographySolver.intersectLinesP2(quadPx[0], quadPx[1], quadPx[3], quadPx[2])
                    val vVert = HomographySolver.intersectLinesP2(quadPx[0], quadPx[3], quadPx[1], quadPx[2])

                    fun drawVp(vp: Vec2?, e1a: Vec2, e1b: Vec2, e2a: Vec2, e2b: Vec2) {
                        if (vp == null || vp.norm() > 8000.0) return
                        val vo = Offset(vp.x.toFloat(), vp.y.toFloat())
                        drawLine(LabColors.AxisX.copy(alpha = 0.35f), Offset(e1a.x.toFloat(), e1a.y.toFloat()), vo, 1.5f, pathEffect = dash)
                        drawLine(LabColors.AxisX.copy(alpha = 0.35f), Offset(e2a.x.toFloat(), e2a.y.toFloat()), vo, 1.5f, pathEffect = dash)
                        drawCircle(LabColors.AxisX, radius = 6.5f, center = vo)
                    }
                    drawVp(vHoriz, quadPx[0], quadPx[1], quadPx[3], quadPx[2])
                    drawVp(vVert, quadPx[0], quadPx[3], quadPx[1], quadPx[2])

                    if (vHoriz != null && vVert != null && vHoriz.norm() < 8000.0 && vVert.norm() < 8000.0) {
                        drawLine(
                            color = LabColors.AxisX.copy(alpha = 0.85f),
                            start = Offset(vHoriz.x.toFloat(), vHoriz.y.toFloat()),
                            end = Offset(vVert.x.toFloat(), vVert.y.toFloat()),
                            strokeWidth = 2.2f,
                            pathEffect = dash
                        )
                    }
                }

                // 3. Projected 3D AR Cube & RGB Triad via K^-1 H -> SE(3)
                if (showArCube && poseEst != null) {
                    drawArCubeAndTriad(poseEst, virtualK, halfW = 0.35, halfH = 0.35, cubeHeight = 0.70)
                }

                // 4. Cross-ratio 4 collinear dots (A, B, C, D) along bottom edge
                crPts?.forEach { pt ->
                    drawCircle(LabColors.Success, radius = 5.5f, center = Offset(pt.x.toFloat(), pt.y.toFloat()))
                }

                // 5. Draggable corner handles
                quadPx.forEachIndexed { idx, p ->
                    val o = Offset(p.x.toFloat(), p.y.toFloat())
                    val isDragging = idx == activeHandleIdx
                    drawCircle(
                        color = if (isDragging) LabColors.Accent else LabColors.Accel,
                        radius = if (isDragging) 18f else 13f,
                        center = o,
                        style = Stroke(width = 3.2f)
                    )
                    drawCircle(LabColors.Background, radius = 6f, center = o)
                }
            }

            // Legend overlay
            Row(
                modifier = Modifier
                    .align(Alignment.BottomStart)
                    .padding(10.dp)
                    .background(LabColors.Background.copy(alpha = 0.80f), RoundedCornerShape(8.dp))
                    .padding(horizontal = 8.dp, vertical = 4.dp),
                horizontalArrangement = Arrangement.spacedBy(8.dp)
            ) {
                Text("○ Drag 4 corners", color = LabColors.Accel, fontSize = 10.sp, fontWeight = FontWeight.Bold)
                Text("● CR pts", color = LabColors.Success, fontSize = 10.sp, fontWeight = FontWeight.Bold)
                if (showVanishing) Text("┄ l_∞", color = LabColors.AxisX, fontSize = 10.sp, fontWeight = FontWeight.Bold)
            }
        }

        LatexFormulaCard(
            latex = """\tilde{\mathbf{u}}' \sim H\tilde{\mathbf{u}}, \quad H = T_{\text{dst}}^{-1}\tilde{H}T_{\text{src}}, \quad K^{-1}H = \lambda[\mathbf{r}_1,\mathbf{r}_2,\mathbf{t}]""",
            accentHex = "#38BDF8"
        )

        // Metrics & Toggles Card
        Column(
            modifier = Modifier
                .fillMaxWidth()
                .background(LabColors.Surface, RoundedCornerShape(14.dp))
                .border(1.dp, LabColors.Border, RoundedCornerShape(14.dp))
                .padding(14.dp),
            verticalArrangement = Arrangement.spacedBy(10.dp)
        ) {
            // Projective Invariant vs Euclidean Ratio
            Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.SpaceBetween) {
                StatCell7("Cross-Ratio CR", "%.4f".format(crVal), LabColors.Success)
                StatCell7("Length |AB|/|BC|", "%.3f".format(lenRatio), LabColors.Accel)
                StatCell7("RMS Err", "${"%.2f".format(normRes?.rmsReprojectionError ?: 0.0)} px", LabColors.Gyro)
            }

            // Hartley Normalization Conditioning Proof
            Column(
                modifier = Modifier
                    .fillMaxWidth()
                    .background(LabColors.Background, RoundedCornerShape(10.dp))
                    .border(1.dp, LabColors.Border, RoundedCornerShape(10.dp))
                    .padding(10.dp),
                verticalArrangement = Arrangement.spacedBy(4.dp)
            ) {
                Text("DLT Numerical Conditioning κ(A) = σ₁ / σ₈", color = LabColors.Accent, fontSize = 11.5.sp, fontWeight = FontWeight.Bold)
                Text(
                    text = "Hartley Normalized κ = ${"%.1f".format(normRes?.conditionNumber ?: 0.0)}  (well-conditioned!)",
                    color = LabColors.Success, fontSize = 11.sp, fontFamily = FontFamily.Monospace
                )
                Text(
                    text = "Raw Unnormalized κ   = ${"%.2e".format(rawRes?.conditionNumber ?: 0.0)}  (ill-conditioned!)",
                    color = LabColors.Danger, fontSize = 11.sp, fontFamily = FontFamily.Monospace
                )
                if (normRes != null) {
                    val m = normRes.h
                    Text(
                        text = "H = [${"%.2f".format(m.m00)}, ${"%.2f".format(m.m01)}, ${"%.1f".format(m.m02)};  " +
                            "${"%.2f".format(m.m10)}, ${"%.2f".format(m.m11)}, ${"%.1f".format(m.m12)};  " +
                            "${"%.4f".format(m.m20)}, ${"%.4f".format(m.m21)}, 1.00]",
                        color = LabColors.TextSecondary, fontSize = 10.sp, fontFamily = FontFamily.Monospace
                    )
                }
            }

            // Switches
            ToggleRow7("Project 3D AR Cube (K⁻¹H → SE(3))", showArCube, LabColors.Accel, onToggleArCube)
            ToggleRow7("Show Vanishing Points & Horizon l_∞", showVanishing, LabColors.AxisX, onToggleVanishing)

            OutlinedButton(onClick = onReset, modifier = Modifier.fillMaxWidth(), shape = RoundedCornerShape(10.dp)) {
                Text("Reset Perspective Quad", fontSize = 12.sp, color = LabColors.Accent)
            }
        }
        Spacer(modifier = Modifier.height(14.dp))
    }
}

@Composable
private fun RectifyAndArCameraLab(
    controller: Camera2Controller,
    hasPermission: Boolean,
    onRequestPermission: () -> Unit
) {
    val lifecycleOwner = LocalLifecycleOwner.current
    LaunchedEffect(controller) {
        controller.ensureProfileLoaded()
    }
    val profile by controller.profileState.collectAsState()
    val isStreaming by remember(controller) {
        controller.telemetry.map { it.streaming }.distinctUntilChanged()
    }.collectAsState(initial = false)

    var textureViewRef by remember { mutableStateOf<TextureView?>(null) }
    var surfaceTexRef by remember { mutableStateOf<SurfaceTexture?>(null) }

    var frozenBitmap by remember { mutableStateOf<Bitmap?>(null) }
    var rectifiedBitmap by remember { mutableStateOf<Bitmap?>(null) }
    val frozenImageBitmap = remember(frozenBitmap) { frozenBitmap?.asImageBitmap() }
    val rectifiedImageBitmap = remember(rectifiedBitmap) { rectifiedBitmap?.asImageBitmap() }
    var rectifyMode by remember { mutableStateOf(RectifyMode.AR_OVERLAY) }
    var aspect by remember { mutableStateOf(PlaneAspect.A4) }

    // 4 draggable corner handles in normalized [0..1] frozen-photo coordinates
    var photoCorners by remember {
        mutableStateOf(listOf(Vec2(0.24, 0.25), Vec2(0.76, 0.25), Vec2(0.82, 0.75), Vec2(0.18, 0.75)))
    }
    var activeHandle by remember { mutableIntStateOf(-1) }

    // Run camera only while live (not frozen)
    val shouldStreamCamera = hasPermission && frozenBitmap == null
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

    // Compute calibrated homography + SE(3) pose for the frozen photo
    val bmpW = (frozenBitmap?.width ?: 600).toDouble()
    val bmpH = (frozenBitmap?.height ?: 800).toDouble()
    val halfW = aspect.widthUnits * 0.5
    val halfH = aspect.heightUnits * 0.5
    val planeCorners = listOf(Vec2(-halfW, -halfH), Vec2(halfW, -halfH), Vec2(halfW, halfH), Vec2(-halfW, halfH))
    val imgCornersPx = photoCorners.map { Vec2(it.x * bmpW, it.y * bmpH) }

    val hRes = remember(imgCornersPx, aspect, frozenBitmap) {
        if (frozenBitmap == null) null else HomographySolver.solveDlt(planeCorners, imgCornersPx, normalize = true)
    }
    val kBmp = remember(bmpW, bmpH, profile) {
        profile.intrinsicsForDisplay(bmpW.toInt(), bmpH.toInt())
    }
    val arPose = remember(hRes, kBmp) {
        hRes?.let { HomographySolver.decomposePlanarPose(it.h, kBmp) }
    }

    // Recompute bilinear-rectified scan off the main thread whenever switching to RECTIFIED mode or moving corners
    LaunchedEffect(frozenBitmap, hRes, rectifyMode, aspect) {
        val src = frozenBitmap
        val hMat = hRes?.h
        if (src != null && hMat != null && rectifyMode == RectifyMode.RECTIFIED) {
            rectifiedBitmap = withContext(Dispatchers.Default) {
                val outW = 480
                val outH = (outW * (aspect.heightUnits / aspect.widthUnits)).toInt().coerceIn(280, 680)
                warpPlanarRectify(src, hMat, aspect.widthUnits, aspect.heightUnits, outW, outH)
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
        if (!hasPermission) {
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
                    text = "Grant camera access to capture a tilted book, A4 page, or poster, rectify it into a bird's-eye scan via H⁻¹, and overlay a 3D AR cube via K⁻¹H → SE(3).",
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
        } else if (frozenBitmap == null) {
            // LIVE CAMERA CAPTURE VIEW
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
                    text = "Point at an angled book, A4 paper, or screen, then tap Freeze Frame",
                    color = LabColors.TextPrimary,
                    fontSize = 11.sp,
                    modifier = Modifier
                        .align(Alignment.TopStart)
                        .padding(10.dp)
                        .background(LabColors.Background.copy(alpha = 0.80f), RoundedCornerShape(8.dp))
                        .padding(horizontal = 8.dp, vertical = 4.dp)
                )
            }

            Button(
                onClick = {
                    val tv = textureViewRef
                    val captured = tv?.getBitmap(600, 800)
                    if (captured != null) {
                        frozenBitmap = captured
                        rectifiedBitmap = null
                        rectifyMode = RectifyMode.AR_OVERLAY
                        controller.stop()
                    }
                },
                enabled = isStreaming,
                modifier = Modifier.fillMaxWidth(),
                shape = RoundedCornerShape(12.dp),
                colors = ButtonDefaults.buttonColors(containerColor = LabColors.Accent, contentColor = LabColors.Background)
            ) {
                Text("Freeze Frame for 4-Corner Homography", fontSize = 13.sp, fontWeight = FontWeight.Bold)
            }
        } else {
            // FROZEN PHOTO — AR OVERLAY OR BIRD'S-EYE RECTIFIED SCAN
            Row(
                modifier = Modifier
                    .fillMaxWidth()
                    .clip(RoundedCornerShape(10.dp))
                    .background(LabColors.Surface)
                    .border(1.dp, LabColors.Border, RoundedCornerShape(10.dp))
                    .padding(3.dp),
                horizontalArrangement = Arrangement.spacedBy(4.dp)
            ) {
                RectifyMode.entries.forEach { m ->
                    val sel = rectifyMode == m
                    Box(
                        modifier = Modifier
                            .weight(1f)
                            .clip(RoundedCornerShape(7.dp))
                            .background(if (sel) LabColors.Accent else Color.Transparent)
                            .clickable { rectifyMode = m }
                            .padding(vertical = 8.dp),
                        contentAlignment = Alignment.Center
                    ) {
                        Text(m.label, color = if (sel) LabColors.Background else LabColors.TextSecondary, fontSize = 12.sp, fontWeight = FontWeight.SemiBold)
                    }
                }
            }

            if (rectifyMode == RectifyMode.AR_OVERLAY) {
                val latestPhotoCorners by rememberUpdatedState(photoCorners)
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
                                    var bestD = 120f
                                    latestPhotoCorners.forEachIndexed { idx, c ->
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
                                        val curList = latestPhotoCorners
                                        val cur = curList[i]
                                        val updated = curList.toMutableList()
                                        updated[i] = Vec2(
                                            (cur.x + drag.x / size.width).coerceIn(0.03, 0.97),
                                            (cur.y + drag.y / size.height).coerceIn(0.03, 0.97)
                                        )
                                        photoCorners = updated
                                    }
                                }
                            )
                        }
                ) {
                    frozenImageBitmap?.let { imgBmp ->
                        Image(
                            bitmap = imgBmp,
                            contentDescription = "Captured plane",
                            contentScale = ContentScale.FillBounds,
                            modifier = Modifier.fillMaxSize()
                        )
                    }

                    Canvas(modifier = Modifier.fillMaxSize()) {
                        val sx = size.width / bmpW.toFloat()
                        val sy = size.height / bmpH.toFloat()

                        // Draw quad border
                        for (i in 0 until 4) {
                            val p0 = photoCorners[i]
                            val p1 = photoCorners[(i + 1) % 4]
                            drawLine(
                                color = LabColors.Accent,
                                start = Offset((p0.x * size.width).toFloat(), (p0.y * size.height).toFloat()),
                                end = Offset((p1.x * size.width).toFloat(), (p1.y * size.height).toFloat()),
                                strokeWidth = 3f
                            )
                        }

                        // Project 3D AR cube + XYZ axes onto the real photo!
                        arPose?.let { pose ->
                            drawArCubeAndTriad(
                                pose = pose,
                                k = kBmp,
                                halfW = halfW * 0.65,
                                halfH = halfH * 0.65,
                                cubeHeight = aspect.widthUnits * 0.65,
                                scaleX = sx,
                                scaleY = sy
                            )
                        }

                        // Corner handles
                        photoCorners.forEachIndexed { idx, c ->
                            val o = Offset((c.x * size.width).toFloat(), (c.y * size.height).toFloat())
                            val drag = idx == activeHandle
                            drawCircle(if (drag) LabColors.Accent else LabColors.Accel, radius = if (drag) 22f else 15f, center = o, style = Stroke(3.5f))
                            drawCircle(LabColors.Background.copy(alpha = 0.7f), radius = 5f, center = o)
                        }
                    }

                    Text(
                        text = "Drag the 4 yellow handles onto the plane corners",
                        color = LabColors.TextPrimary,
                        fontSize = 10.5.sp,
                        modifier = Modifier
                            .align(Alignment.TopStart)
                            .padding(10.dp)
                            .background(LabColors.Background.copy(alpha = 0.80f), RoundedCornerShape(8.dp))
                            .padding(horizontal = 8.dp, vertical = 4.dp)
                    )
                }
            } else {
                // BIRD'S-EYE RECTIFIED BITMAP VIEW
                Box(
                    modifier = Modifier
                        .fillMaxWidth()
                        .height(340.dp)
                        .clip(RoundedCornerShape(16.dp))
                        .background(LabColors.Background)
                        .border(1.dp, LabColors.Success.copy(alpha = 0.6f), RoundedCornerShape(16.dp))
                        .padding(8.dp),
                    contentAlignment = Alignment.Center
                ) {
                    val rectImg = rectifiedImageBitmap
                    if (rectImg != null) {
                        Image(
                            bitmap = rectImg,
                            contentDescription = "Rectified top-down scan",
                            contentScale = ContentScale.Fit,
                            modifier = Modifier.fillMaxSize()
                        )
                    } else {
                        Text("Warping pixels via H⁻¹...", color = LabColors.TextSecondary, fontSize = 12.sp)
                    }
                }
            }

            // Aspect Ratio Selector & Pose Readout Card
            Column(
                modifier = Modifier
                    .fillMaxWidth()
                    .background(LabColors.Surface, RoundedCornerShape(14.dp))
                    .border(1.dp, LabColors.Border, RoundedCornerShape(14.dp))
                    .padding(14.dp),
                verticalArrangement = Arrangement.spacedBy(10.dp)
            ) {
                Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(6.dp)) {
                    PlaneAspect.entries.forEach { a ->
                        val sel = aspect == a
                        Box(
                            modifier = Modifier
                                .weight(1f)
                                .clip(RoundedCornerShape(8.dp))
                                .background(if (sel) LabColors.Accent.copy(alpha = 0.2f) else LabColors.Background)
                                .border(1.dp, if (sel) LabColors.Accent else LabColors.Border, RoundedCornerShape(8.dp))
                                .clickable { aspect = a }
                                .padding(vertical = 7.dp),
                            contentAlignment = Alignment.Center
                        ) {
                            Text(a.label, color = if (sel) LabColors.Accent else LabColors.TextSecondary, fontSize = 11.sp, fontWeight = FontWeight.SemiBold)
                        }
                    }
                }

                arPose?.let { pose ->
                    val distUnits = pose.translation.norm()
                    val normalZ = abs(pose.rotation.matrix.col2().z).coerceIn(0.0, 1.0)
                    val tiltDeg = acos(normalZ) * 180.0 / PI
                    Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.SpaceBetween) {
                        StatCell7("Cam Dist ‖t‖", "${"%.2f".format(distUnits)} W", LabColors.Gyro)
                        StatCell7("Plane Tilt", "${"%.1f".format(tiltDeg)}°", LabColors.Accel)
                        StatCell7("Hartley κ", "${"%.1f".format(hRes?.conditionNumber ?: 0.0)}", LabColors.Success)
                    }
                }

                OutlinedButton(
                    onClick = {
                        frozenBitmap = null
                        rectifiedBitmap = null
                    },
                    modifier = Modifier.fillMaxWidth(),
                    shape = RoundedCornerShape(10.dp)
                ) {
                    Text("Retake Photo (Resume Live Camera2)", fontSize = 12.sp, color = LabColors.Accent)
                }
            }
        }
        Spacer(modifier = Modifier.height(14.dp))
    }
}

/**
 * Draws a 3D wireframe cube + RGB XYZ coordinate axes standing perpendicular to the Z_W = 0 plane
 * (rising toward the camera along -Z_W so the cube stands UP out of the plane!).
 */
private fun DrawScope.drawArCubeAndTriad(
    pose: SE3,
    k: CameraIntrinsics,
    halfW: Double,
    halfH: Double,
    cubeHeight: Double,
    scaleX: Float = 1f,
    scaleY: Float = 1f
) {
    // Choose sign of Z so cube extrudes toward the camera (positive dot with -t_CW)
    val camPosInPlane = pose.inverse().translation
    val zSign = if (camPosInPlane.z >= 0.0) 1.0 else -1.0
    val zTop = zSign * cubeHeight

    fun proj(pW: Vec3): Offset? {
        val uv = k.projectWorld(pW, pose) ?: return null
        return Offset((uv.x * scaleX).toFloat(), (uv.y * scaleY).toFloat())
    }

    val base = listOf(
        Vec3(-halfW, -halfH, 0.0), Vec3(halfW, -halfH, 0.0),
        Vec3(halfW, halfH, 0.0), Vec3(-halfW, halfH, 0.0)
    ).map { proj(it) }
    val top = listOf(
        Vec3(-halfW, -halfH, zTop), Vec3(halfW, -halfH, zTop),
        Vec3(halfW, halfH, zTop), Vec3(-halfW, halfH, zTop)
    ).map { proj(it) }

    for (i in 0 until 4) {
        val b0 = base[i]; val b1 = base[(i + 1) % 4]
        val t0 = top[i]; val t1 = top[(i + 1) % 4]
        if (b0 != null && b1 != null) drawLine(LabColors.Accel.copy(alpha = 0.85f), b0, b1, 2.5f)
        if (t0 != null && t1 != null) drawLine(LabColors.Accel, t0, t1, 3.2f)
        if (b0 != null && t0 != null) drawLine(LabColors.Accel.copy(alpha = 0.9f), b0, t0, 2.8f)
    }

    // RGB Coordinate Triad at plane origin
    val o = proj(Vec3.ZERO)
    val ax = proj(Vec3(halfW * 1.15, 0.0, 0.0))
    val ay = proj(Vec3(0.0, halfH * 1.15, 0.0))
    val az = proj(Vec3(0.0, 0.0, zTop * 1.25))
    if (o != null && ax != null) drawLine(LabColors.AxisX, o, ax, 4.5f)
    if (o != null && ay != null) drawLine(LabColors.AxisY, o, ay, 4.5f)
    if (o != null && az != null) drawLine(LabColors.AxisZ, o, az, 4.5f)
}

/**
 * Inverse-mapping bilinear planar rectification: for every destination pixel (u_dst, v_dst)
 * on the flat metric plane, maps forward via H_plane_to_img into the captured photo and
 * bilinearly samples the 4 surrounding RGB pixels (zero holes!).
 */
private fun warpPlanarRectify(
    src: Bitmap,
    hPlaneToImg: Mat3,
    planeW: Double,
    planeH: Double,
    outW: Int,
    outH: Int
): Bitmap {
    val srcW = src.width
    val srcH = src.height
    val srcPixels = IntArray(srcW * srcH)
    src.getPixels(srcPixels, 0, srcW, 0, 0, srcW, srcH)

    val outPixels = IntArray(outW * outH)
    val halfW = planeW * 0.5
    val halfH = planeH * 0.5

    for (y in 0 until outH) {
        val py = -halfH + (y.toDouble() / (outH - 1).coerceAtLeast(1)) * planeH
        for (x in 0 until outW) {
            val px = -halfW + (x.toDouble() / (outW - 1).coerceAtLeast(1)) * planeW
            val uv = HomographySolver.apply(hPlaneToImg, Vec2(px, py)) ?: continue
            val sx = uv.x
            val sy = uv.y
            val x0 = floor(sx).toInt()
            val y0 = floor(sy).toInt()
            if (x0 < 0 || y0 < 0 || x0 >= srcW - 1 || y0 >= srcH - 1) continue

            val fx = (sx - x0).toFloat()
            val fy = (sy - y0).toFloat()
            val c00 = srcPixels[y0 * srcW + x0]
            val c10 = srcPixels[y0 * srcW + x0 + 1]
            val c01 = srcPixels[(y0 + 1) * srcW + x0]
            val c11 = srcPixels[(y0 + 1) * srcW + x0 + 1]

            val r = bilerp((c00 shr 16) and 0xFF, (c10 shr 16) and 0xFF, (c01 shr 16) and 0xFF, (c11 shr 16) and 0xFF, fx, fy)
            val g = bilerp((c00 shr 8) and 0xFF, (c10 shr 8) and 0xFF, (c01 shr 8) and 0xFF, (c11 shr 8) and 0xFF, fx, fy)
            val b = bilerp(c00 and 0xFF, c10 and 0xFF, c01 and 0xFF, c11 and 0xFF, fx, fy)
            outPixels[y * outW + x] = (0xFF shl 24) or (r shl 16) or (g shl 8) or b
        }
    }

    return Bitmap.createBitmap(outPixels, outW, outH, Bitmap.Config.ARGB_8888)
}

private fun bilerp(c00: Int, c10: Int, c01: Int, c11: Int, fx: Float, fy: Float): Int {
    val top = c00 + (c10 - c00) * fx
    val bot = c01 + (c11 - c01) * fx
    return (top + (bot - top) * fy).toInt().coerceIn(0, 255)
}

@Composable
private fun ToggleRow7(label: String, checked: Boolean, color: Color, onCheckedChange: (Boolean) -> Unit) {
    Row(
        modifier = Modifier
            .fillMaxWidth()
            .background(LabColors.Background, RoundedCornerShape(10.dp))
            .border(1.dp, LabColors.Border, RoundedCornerShape(10.dp))
            .padding(horizontal = 12.dp, vertical = 4.dp),
        horizontalArrangement = Arrangement.SpaceBetween,
        verticalAlignment = Alignment.CenterVertically
    ) {
        Text(label, color = LabColors.TextPrimary, fontSize = 12.sp, fontWeight = FontWeight.Medium)
        Switch(
            checked = checked,
            onCheckedChange = onCheckedChange,
            colors = SwitchDefaults.colors(checkedTrackColor = color)
        )
    }
}

@Composable
private fun StatCell7(label: String, value: String, color: Color) {
    Column(horizontalAlignment = Alignment.CenterHorizontally) {
        Text(label, color = LabColors.TextSecondary, fontSize = 10.sp)
        Text(value, color = color, fontSize = 13.sp, fontFamily = FontFamily.Monospace, fontWeight = FontWeight.Bold)
    }
}
