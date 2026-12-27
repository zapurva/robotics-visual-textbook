package com.robotics.textbook.ui.chapters

import android.Manifest
import android.content.pm.PackageManager
import android.graphics.SurfaceTexture
import android.view.TextureView
import androidx.activity.compose.rememberLauncherForActivityResult
import androidx.activity.result.contract.ActivityResultContracts
import androidx.compose.foundation.Canvas
import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.clickable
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
import androidx.compose.material.icons.Icons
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
import androidx.compose.runtime.DisposableEffect
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableFloatStateOf
import androidx.compose.runtime.mutableIntStateOf
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.Path
import androidx.compose.ui.graphics.PathEffect
import androidx.compose.ui.graphics.drawscope.Stroke
import androidx.compose.ui.input.pointer.pointerInput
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
import com.robotics.textbook.gl.GlSceneRenderer
import com.robotics.textbook.gl.SceneState
import com.robotics.textbook.gl.SceneTrail
import com.robotics.textbook.gl.SceneVector
import com.robotics.textbook.gl.Viewport3D
import com.robotics.textbook.math.CameraIntrinsics
import com.robotics.textbook.math.DistortionCoeffs
import com.robotics.textbook.math.SE3
import com.robotics.textbook.math.SO3
import com.robotics.textbook.math.Vec2
import com.robotics.textbook.math.Vec3
import com.robotics.textbook.ui.components.ChapterLabShell
import com.robotics.textbook.ui.components.LatexFormulaCard
import com.robotics.textbook.ui.components.ViewportOverlayContainer
import com.robotics.textbook.ui.theme.LabColors
import com.robotics.textbook.ui.theme.LabIcons
import kotlin.math.PI
import kotlin.math.acos
import kotlin.math.tan

private enum class Chapter6Tab(val label: String) {
    READ("Read"),
    PINHOLE_SANDBOX("Pinhole & Lens"),
    LIVE_CAMERA2("Live Camera2")
}

private enum class SandboxViewMode(val label: String) {
    DISTORTION_2D("2D Distortion Grid"),
    FRUSTUM_3D("3D SE(3) Frustum")
}

@Composable
fun Chapter6Screen(onBack: () -> Unit) {
    val context = LocalContext.current
    val frustumRenderer = remember { GlSceneRenderer() }

    var activeTab by remember { mutableStateOf(Chapter6Tab.READ) }

    // --- Tab 2: Pinhole & Distortion Sandbox State ---
    var sandboxMode by remember { mutableStateOf(SandboxViewMode.DISTORTION_2D) }
    var focalMm by remember { mutableFloatStateOf(28f) }     // 14mm .. 85mm full-frame equiv
    var k1 by remember { mutableFloatStateOf(-0.22f) }       // -0.45 .. +0.45
    var p1 by remember { mutableFloatStateOf(0.0f) }         // -0.06 .. +0.06
    var cxShiftFrac by remember { mutableFloatStateOf(0f) }  // -0.15 .. +0.15 (simulates OIS)

    // --- Tab 3: Live Camera2 State ---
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

    var manualFocus by remember { mutableStateOf(false) }
    var focusDiopters by remember { mutableFloatStateOf(0f) }
    var oisEnabled by remember { mutableStateOf(false) }

    val subtitle = when (activeTab) {
        Chapter6Tab.READ -> "Track 2 • Standalone Projective Geometry Textbook"
        Chapter6Tab.PINHOLE_SANDBOX -> "Virtual Full-Frame 36×24mm • f = ${"%.0f".format(focalMm)}mm"
        Chapter6Tab.LIVE_CAMERA2 -> "Camera2 Live Lab • Focus Breathing, OIS & K⁻¹ Bearing Rays"
    }

    ChapterLabShell(
        title = "Ch 6: Pinhole, SE(3) & Distortion",
        subtitle = subtitle,
        onBack = onBack,
        tabLabels = Chapter6Tab.entries.map { it.label },
        selectedTabIndex = activeTab.ordinal,
        onSelectTab = { activeTab = Chapter6Tab.entries[it] },
        chapter = CHAPTER_6_TEXTBOOK,
        onOpenLab = { key ->
            when (key) {
                "pinhole_sandbox" -> activeTab = Chapter6Tab.PINHOLE_SANDBOX
                "camera2_live" -> activeTab = Chapter6Tab.LIVE_CAMERA2
            }
        },
        isReadTab = activeTab == Chapter6Tab.READ,
        topBarActions = {
            if (activeTab == Chapter6Tab.PINHOLE_SANDBOX) {
                if (sandboxMode == SandboxViewMode.FRUSTUM_3D) {
                    IconButton(onClick = { frustumRenderer.camera.reset() }) {
                        Icon(Icons.Default.Refresh, contentDescription = "Reset 3D Camera")
                    }
                }
                IconButton(onClick = {
                    focalMm = 28f; k1 = 0f; p1 = 0f; cxShiftFrac = 0f
                }) {
                    Icon(LabIcons.RestartAlt, contentDescription = "Reset Ideal Pinhole")
                }
            }
        }
    ) {
        when (activeTab) {
            Chapter6Tab.PINHOLE_SANDBOX -> PinholeSandboxView(
                renderer = frustumRenderer,
                mode = sandboxMode,
                focalMm = focalMm,
                k1 = k1,
                p1 = p1,
                cxShiftFrac = cxShiftFrac,
                onModeChange = { sandboxMode = it },
                onFocalChange = { focalMm = it },
                onK1Change = { k1 = it },
                onP1Change = { p1 = it },
                onCxShiftChange = { cxShiftFrac = it },
                onResetIdeal = {
                    focalMm = 28f; k1 = 0f; p1 = 0f; cxShiftFrac = 0f
                }
            )

            Chapter6Tab.LIVE_CAMERA2 -> LiveCamera2LabView(
                controller = cameraController,
                hasPermission = hasCameraPerm,
                manualFocus = manualFocus,
                focusDiopters = focusDiopters,
                oisEnabled = oisEnabled,
                onRequestPermission = { permissionLauncher.launch(Manifest.permission.CAMERA) },
                onManualFocusChange = { enabled ->
                    manualFocus = enabled
                    cameraController.updateControls(enabled, focusDiopters, oisEnabled)
                },
                onFocusDioptersChange = { d ->
                    focusDiopters = d
                    if (manualFocus) cameraController.updateControls(true, d, oisEnabled)
                },
                onOisChange = { enabled ->
                    oisEnabled = enabled
                    cameraController.updateControls(manualFocus, focusDiopters, enabled)
                }
            )

            Chapter6Tab.READ -> Unit
        }
    }
}

@Composable
private fun PinholeSandboxView(
    renderer: GlSceneRenderer,
    mode: SandboxViewMode,
    focalMm: Float,
    k1: Float,
    p1: Float,
    cxShiftFrac: Float,
    onModeChange: (SandboxViewMode) -> Unit,
    onFocalChange: (Float) -> Unit,
    onK1Change: (Float) -> Unit,
    onP1Change: (Float) -> Unit,
    onCxShiftChange: (Float) -> Unit,
    onResetIdeal: () -> Unit
) {
    // Virtual 1000x750 sensor with 36x24mm full-frame reference
    val baseK = CameraIntrinsics.fromFocalMm(focalMm.toDouble(), 36.0, 27.0, 1000, 750)
    val k = baseK.copy(cx = baseK.cx + cxShiftFrac * baseK.width)
    val dist = DistortionCoeffs(k1 = k1.toDouble(), k2 = (k1 * k1 * 0.25).toDouble(), p1 = p1.toDouble())

    // Build 3D SE(3) frustum scene for OpenGL view
    val frustumScene = remember(k, mode) {
        if (mode != SandboxViewMode.FRUSTUM_3D) {
            SceneState()
        } else {
            val camPosW = Vec3(-1.35, -0.25, 0.20)
            val targetW = Vec3(0.65, 0.0, 0.0)
            val tWc = SE3.lookAtCameraToWorld(camPosW, targetW)
            val corners = k.frustumCornersWorld(tWc, depth = 0.95)
            // Build closed pyramid trails
            val rectLoop = listOf(corners[0], corners[1], corners[2], corners[3], corners[0])
            val rays = corners.map { c -> listOf(camPosW, c) }

            // 3D wireframe cube at targetW (side 0.55)
            val s = 0.275
            val cPts = listOf(
                Vec3(-s, -s, -s), Vec3(s, -s, -s), Vec3(s, s, -s), Vec3(-s, s, -s),
                Vec3(-s, -s, s), Vec3(s, -s, s), Vec3(s, s, s), Vec3(-s, s, s)
            ).map { targetW + it }
            val cubeLoops = listOf(
                listOf(cPts[0], cPts[1], cPts[2], cPts[3], cPts[0]),
                listOf(cPts[4], cPts[5], cPts[6], cPts[7], cPts[4]),
                listOf(cPts[0], cPts[4]), listOf(cPts[1], cPts[5]),
                listOf(cPts[2], cPts[6]), listOf(cPts[3], cPts[7])
            )

            SceneState(
                bodyRotation = SO3.IDENTITY,
                showPrimaryBody = false,
                showGrid = true,
                showUnitSphere = false,
                showWorldAxes = false,
                vectors = listOf(
                    // Camera optical axis +Z_C
                    SceneVector(tWc.rotation * Vec3(0.0, 0.0, 1.35), 0.22f, 0.74f, 0.97f, inBodyFrame = false, origin = camPosW),
                    // Camera +X_C (right) and +Y_C (down)
                    SceneVector(tWc.rotation * Vec3(0.45, 0.0, 0.0), 0.96f, 0.25f, 0.37f, inBodyFrame = false, origin = camPosW),
                    SceneVector(tWc.rotation * Vec3(0.0, 0.45, 0.0), 0.13f, 0.77f, 0.37f, inBodyFrame = false, origin = camPosW)
                ),
                trails = buildList {
                    add(SceneTrail(rectLoop, 0.13f, 0.83f, 0.93f, breakJumpThreshold = 10.0, fadeAlongTrail = false))
                    rays.forEach { add(SceneTrail(it, 0.22f, 0.74f, 0.97f, breakJumpThreshold = 10.0, fadeAlongTrail = false)) }
                    cubeLoops.forEach { add(SceneTrail(it, 0.98f, 0.75f, 0.14f, breakJumpThreshold = 10.0, fadeAlongTrail = false)) }
                }
            )
        }
    }

    // Measure max corner pixel distortion error
    val cornerIdeal = k.projectIdeal(Vec3(0.55, 0.41, 1.0))
    val cornerDist = k.projectDistorted(Vec3(0.55, 0.41, 1.0), dist)
    val cornerErrPx = if (cornerIdeal != null && cornerDist != null) (cornerDist - cornerIdeal).norm() else 0.0

    Column(
        modifier = Modifier
            .fillMaxSize()
            .padding(horizontal = 14.dp, vertical = 10.dp),
        verticalArrangement = Arrangement.spacedBy(10.dp)
    ) {
        // Mode switcher: 2D Distortion Grid | 3D SE(3) Frustum (pinned)
        Row(
            modifier = Modifier
                .fillMaxWidth()
                .clip(RoundedCornerShape(10.dp))
                .background(LabColors.Surface)
                .border(1.dp, LabColors.Border, RoundedCornerShape(10.dp))
                .padding(3.dp),
            horizontalArrangement = Arrangement.spacedBy(4.dp)
        ) {
            SandboxViewMode.entries.forEach { m ->
                val selected = mode == m
                Box(
                    modifier = Modifier
                        .weight(1f)
                        .clip(RoundedCornerShape(7.dp))
                        .background(if (selected) LabColors.Accent else Color.Transparent)
                        .clickable { onModeChange(m) }
                        .padding(vertical = 7.dp),
                    contentAlignment = Alignment.Center
                ) {
                    Text(
                        text = m.label,
                        color = if (selected) LabColors.Background else LabColors.TextSecondary,
                        fontSize = 11.5.sp,
                        fontWeight = FontWeight.SemiBold
                    )
                }
            }
        }

        // Main Visual Viewport pinned outside verticalScroll so OpenGL SurfaceView never clips or conflicts with scroll
        ViewportOverlayContainer(height = 265.dp) {
            if (mode == SandboxViewMode.DISTORTION_2D) {
                DistortionGridCanvas(
                    k = k,
                    dist = dist,
                    modifier = Modifier.fillMaxSize().background(LabColors.Background)
                )
            } else {
                Viewport3D(sceneState = frustumScene, renderer = renderer, modifier = Modifier.fillMaxSize())
                Text(
                    text = "Drag to orbit 3D frustum • Amber = target cube",
                    color = LabColors.TextSecondary,
                    fontSize = 10.5.sp,
                    modifier = Modifier
                        .align(Alignment.BottomStart)
                        .padding(10.dp)
                        .background(LabColors.Background.copy(alpha = 0.78f), RoundedCornerShape(8.dp))
                        .padding(horizontal = 8.dp, vertical = 4.dp)
                )
            }
        }

        Column(
            modifier = Modifier
                .weight(1f)
                .verticalScroll(rememberScrollState()),
            verticalArrangement = Arrangement.spacedBy(10.dp)
        ) {
            LatexFormulaCard(
                latex = if (mode == SandboxViewMode.DISTORTION_2D) {
                    """x_d = x_n(1 + k_1 r^2 + k_2 r^4) + 2p_1 x_n y_n, \quad u = f_x x_d + c_x"""
                } else {
                    """\lambda\tilde{\mathbf{u}} = K\,[R_{CW}\mid\mathbf{t}_{CW}]\,\tilde{\mathbf{P}}_W, \quad \mathrm{HFOV} = 2\arctan\!\left(\frac{W}{2f_x}\right)"""
                },
                accentHex = if (mode == SandboxViewMode.DISTORTION_2D) "#FBBF24" else "#38BDF8"
            )

            // Parameter Sliders Card
            Column(
                modifier = Modifier
                    .fillMaxWidth()
                    .background(LabColors.Surface, RoundedCornerShape(14.dp))
                    .border(1.dp, LabColors.Border, RoundedCornerShape(14.dp))
                    .padding(14.dp),
                verticalArrangement = Arrangement.spacedBy(8.dp)
            ) {
                Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.SpaceBetween) {
                    MetricTag("f_x", "${"%.0f".format(k.fx)} px", LabColors.Accent)
                    MetricTag("H-FOV", "${"%.1f".format(k.hfovDeg())}°", LabColors.Gyro)
                    MetricTag("Corner Err", "${"%.1f".format(cornerErrPx)} px", if (cornerErrPx > 15.0) LabColors.Danger else LabColors.Accel)
                }

                ParamSlider(
                    label = "Focal Length f (35mm equiv)",
                    valueText = "${"%.0f".format(focalMm)} mm",
                    value = focalMm,
                    range = 14f..85f,
                    color = LabColors.Accent,
                    onValueChange = onFocalChange
                )
                ParamSlider(
                    label = "Radial Distortion k₁",
                    valueText = "%+.2f (%s)".format(k1, when { k1 < -0.02f -> "Barrel"; k1 > 0.02f -> "Pincushion"; else -> "Ideal" }),
                    value = k1,
                    range = -0.45f..0.45f,
                    color = LabColors.Accel,
                    onValueChange = onK1Change
                )
                ParamSlider(
                    label = "Tangential Distortion p₁",
                    valueText = "%+.3f".format(p1),
                    value = p1,
                    range = -0.06f..0.06f,
                    color = LabColors.Mag,
                    onValueChange = onP1Change
                )
                ParamSlider(
                    label = "Principal Point Shift Δc_x (OIS)",
                    valueText = "%+.0f px".format(cxShiftFrac * k.width),
                    value = cxShiftFrac,
                    range = -0.15f..0.15f,
                    color = LabColors.Gyro,
                    onValueChange = onCxShiftChange
                )

                OutlinedButton(
                    onClick = onResetIdeal,
                    modifier = Modifier.fillMaxWidth(),
                    shape = RoundedCornerShape(10.dp)
                ) {
                    Text("Reset to Ideal Pinhole (k₁ = 0, p₁ = 0)", fontSize = 12.sp, color = LabColors.Accent)
                }
            }
            Spacer(modifier = Modifier.height(14.dp))
        }
    }
}

@Composable
private fun DistortionGridCanvas(
    k: CameraIntrinsics,
    dist: DistortionCoeffs,
    modifier: Modifier = Modifier
) {
    Box(modifier = modifier.padding(10.dp)) {
        Canvas(modifier = Modifier.fillMaxSize()) {
            val sx = size.width / k.width.toFloat()
            val sy = size.height / k.height.toFloat()
            fun toOffset(v: Vec2) = Offset((v.x * sx).toFloat(), (v.y * sy).toFloat())

            // Virtual planar calibration grid at depth Z = 1.6 m spanning [-0.95..0.95] x [-0.70..0.70]
            val zPlane = 1.6
            val xs = (-4..4).map { it * 0.22 }
            val ys = (-3..3).map { it * 0.22 }

            val dash = PathEffect.dashPathEffect(floatArrayOf(8f, 6f), 0f)

            // 1. Ideal pinhole straight grid (dashed cyan)
            for (x in xs) {
                val p0 = k.projectIdeal(Vec3(x, ys.first(), zPlane)) ?: continue
                val p1 = k.projectIdeal(Vec3(x, ys.last(), zPlane)) ?: continue
                drawLine(LabColors.Accent.copy(alpha = 0.35f), toOffset(p0), toOffset(p1), 1.6f, pathEffect = dash)
            }
            for (y in ys) {
                val p0 = k.projectIdeal(Vec3(xs.first(), y, zPlane)) ?: continue
                val p1 = k.projectIdeal(Vec3(xs.last(), y, zPlane)) ?: continue
                drawLine(LabColors.Accent.copy(alpha = 0.35f), toOffset(p0), toOffset(p1), 1.6f, pathEffect = dash)
            }

            // 2. Distorted curved grid lines (solid amber)
            val samples = 24
            for (x in xs) {
                val path = Path()
                for (i in 0..samples) {
                    val y = ys.first() + (ys.last() - ys.first()) * i / samples
                    val pt = k.projectDistorted(Vec3(x, y, zPlane), dist) ?: continue
                    val off = toOffset(pt)
                    if (i == 0) path.moveTo(off.x, off.y) else path.lineTo(off.x, off.y)
                }
                drawPath(path, color = LabColors.Accel, style = Stroke(width = 2.6f))
            }
            for (y in ys) {
                val path = Path()
                for (i in 0..samples) {
                    val x = xs.first() + (xs.last() - xs.first()) * i / samples
                    val pt = k.projectDistorted(Vec3(x, y, zPlane), dist) ?: continue
                    val off = toOffset(pt)
                    if (i == 0) path.moveTo(off.x, off.y) else path.lineTo(off.x, off.y)
                }
                drawPath(path, color = LabColors.Accel, style = Stroke(width = 2.6f))
            }

            // 3. Red pixel displacement arrows on grid intersections
            for (x in xs) {
                for (y in ys) {
                    val pIdeal = k.projectIdeal(Vec3(x, y, zPlane)) ?: continue
                    val pDist = k.projectDistorted(Vec3(x, y, zPlane), dist) ?: continue
                    if ((pDist - pIdeal).norm() > 2.0) {
                        drawLine(LabColors.AxisX, toOffset(pIdeal), toOffset(pDist), strokeWidth = 2.2f)
                        drawCircle(LabColors.AxisX, radius = 3f, center = toOffset(pDist))
                    }
                }
            }

            // 4. Principal point crosshair (cx, cy)
            val cOff = toOffset(Vec2(k.cx, k.cy))
            drawLine(LabColors.Gyro, Offset(cOff.x - 12f, cOff.y), Offset(cOff.x + 12f, cOff.y), 2.5f)
            drawLine(LabColors.Gyro, Offset(cOff.x, cOff.y - 12f), Offset(cOff.x, cOff.y + 12f), 2.5f)
        }

        // Bottom-left legend
        Row(
            modifier = Modifier
                .align(Alignment.BottomStart)
                .background(LabColors.Background.copy(alpha = 0.8f), RoundedCornerShape(6.dp))
                .padding(horizontal = 6.dp, vertical = 3.dp),
            horizontalArrangement = Arrangement.spacedBy(8.dp)
        ) {
            Text("┄ Ideal", color = LabColors.Accent, fontSize = 10.sp)
            Text("━ Distorted", color = LabColors.Accel, fontSize = 10.sp, fontWeight = FontWeight.Bold)
            Text("→ Error", color = LabColors.AxisX, fontSize = 10.sp)
            Text("+ (c_x,c_y)", color = LabColors.Gyro, fontSize = 10.sp)
        }
    }
}

@Composable
private fun LiveCamera2LabView(
    controller: Camera2Controller,
    hasPermission: Boolean,
    manualFocus: Boolean,
    focusDiopters: Float,
    oisEnabled: Boolean,
    onRequestPermission: () -> Unit,
    onManualFocusChange: (Boolean) -> Unit,
    onFocusDioptersChange: (Float) -> Unit,
    onOisChange: (Boolean) -> Unit
) {
    val lifecycleOwner = LocalLifecycleOwner.current
    LaunchedEffect(controller) {
        controller.ensureProfileLoaded()
    }
    val profile by controller.profileState.collectAsState()
    val telemetry by controller.telemetry.collectAsState()

    var previewBoxSize by remember { mutableStateOf(IntSize.Zero) }
    var tapPx by remember { mutableStateOf<Vec2?>(null) }
    var surfaceTexRef by remember { mutableStateOf<SurfaceTexture?>(null) }

    // Ensure camera stops cleanly when leaving tab or backgrounding app
    DisposableEffect(lifecycleOwner, hasPermission) {
        val observer = LifecycleEventObserver { _, event ->
            when (event) {
                Lifecycle.Event.ON_RESUME -> {
                    val st = surfaceTexRef
                    if (hasPermission && st != null) controller.start(st)
                }
                Lifecycle.Event.ON_PAUSE -> controller.stop()
                else -> Unit
            }
        }
        lifecycleOwner.lifecycle.addObserver(observer)
        onDispose {
            lifecycleOwner.lifecycle.removeObserver(observer)
            controller.stop()
        }
    }

    val kView = remember(previewBoxSize, profile) {
        profile.intrinsicsForDisplay(previewBoxSize.width, previewBoxSize.height)
    }
    val distDisplay = remember(profile) { profile.distortionForDisplay() }

    val tappedRay = tapPx?.let { px ->
        val norm = kView.unprojectToNormalized(px, distDisplay)
        val unitRay = Vec3(norm.x, norm.y, 1.0).normalized()
        val offAxisDeg = acos(unitRay.z.coerceIn(-1.0, 1.0)) * 180.0 / PI
        Triple(norm, unitRay, offAxisDeg)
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
                    text = "Grant camera access to stream your phone's real back lens, test manual focus breathing & OIS lock, and tap pixels to unproject 3D bearing rays via K⁻¹.",
                    color = LabColors.TextSecondary,
                    fontSize = 13.sp,
                    lineHeight = 19.sp
                )
                Button(
                    onClick = onRequestPermission,
                    shape = RoundedCornerShape(10.dp),
                    colors = ButtonDefaults.buttonColors(containerColor = LabColors.Accent, contentColor = LabColors.Background)
                ) {
                    Text("Enable Camera2 Live Lab", fontWeight = FontWeight.Bold)
                }
            }
        } else {
            // Live 3:4 Portrait Camera2 Feed with Projective Overlay
            Box(
                modifier = Modifier
                    .fillMaxWidth()
                    .aspectRatio(3f / 4f)
                    .clip(RoundedCornerShape(16.dp))
                    .background(Color.Black)
                    .border(1.dp, LabColors.Border, RoundedCornerShape(16.dp))
                    .onSizeChanged { previewBoxSize = it }
                    .pointerInput(Unit) {
                        detectTapGestures { offset ->
                            tapPx = Vec2(offset.x.toDouble(), offset.y.toDouble())
                        }
                    }
            ) {
                AndroidView(
                    modifier = Modifier.fillMaxSize(),
                    factory = { ctx ->
                        TextureView(ctx).apply {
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

                // Optical Overlay: Principal Point (cx, cy), ±15° / ±30° FOV rings, and Tapped Ray Reticle
                Canvas(modifier = Modifier.fillMaxSize()) {
                    val cx = kView.cx.toFloat()
                    val cy = kView.cy.toFloat()

                    // ±15° and ±30° angular FOV rings around principal point
                    val dash = PathEffect.dashPathEffect(floatArrayOf(10f, 8f), 0f)
                    val r15 = (kView.fx * tan(15.0 * PI / 180.0)).toFloat()
                    val r30 = (kView.fx * tan(30.0 * PI / 180.0)).toFloat()
                    drawCircle(LabColors.Accent.copy(alpha = 0.50f), radius = r15, center = Offset(cx, cy), style = Stroke(1.8f, pathEffect = dash))
                    drawCircle(LabColors.Accent.copy(alpha = 0.35f), radius = r30, center = Offset(cx, cy), style = Stroke(1.5f, pathEffect = dash))

                    // Principal point crosshair
                    drawLine(LabColors.Gyro, Offset(cx - 18f, cy), Offset(cx + 18f, cy), 2.5f)
                    drawLine(LabColors.Gyro, Offset(cx, cy - 18f), Offset(cx, cy + 18f), 2.5f)

                    // Tapped pixel reticle
                    tapPx?.let { tp ->
                        val tOff = Offset(tp.x.toFloat(), tp.y.toFloat())
                        drawLine(LabColors.Accel.copy(alpha = 0.65f), Offset(cx, cy), tOff, 2f, pathEffect = dash)
                        drawCircle(LabColors.Accel, radius = 16f, center = tOff, style = Stroke(2.8f))
                        drawCircle(LabColors.Accel, radius = 3.5f, center = tOff)
                    }
                }

                // Top HUD badge
                Text(
                    text = if (telemetry.errorMessage != null) telemetry.errorMessage
                    else "Tap anywhere to unproject 3D ray d̂_C = K⁻¹ũ / ‖·‖",
                    color = if (telemetry.errorMessage != null) LabColors.Danger else LabColors.TextPrimary,
                    fontSize = 10.5.sp,
                    modifier = Modifier
                        .align(Alignment.TopStart)
                        .padding(10.dp)
                        .background(LabColors.Background.copy(alpha = 0.78f), RoundedCornerShape(8.dp))
                        .padding(horizontal = 8.dp, vertical = 4.dp)
                )

                // Bottom-right live exposure/ISO pill
                Text(
                    text = "${"%.1f".format(telemetry.exposureMs)} ms • ISO ${telemetry.iso} • ${"%.1f".format(telemetry.focusDiopters)} D",
                    color = LabColors.Gyro,
                    fontSize = 10.5.sp,
                    fontFamily = FontFamily.Monospace,
                    modifier = Modifier
                        .align(Alignment.BottomEnd)
                        .padding(10.dp)
                        .background(LabColors.Background.copy(alpha = 0.80f), RoundedCornerShape(8.dp))
                        .padding(horizontal = 8.dp, vertical = 4.dp)
                )
            }
        }

        // Tapped Pixel -> 3D Unprojected Ray Readout
        if (tapPx != null && tappedRay != null) {
            val (norm, ray, angleDeg) = tappedRay
            Column(
                modifier = Modifier
                    .fillMaxWidth()
                    .background(LabColors.Surface, RoundedCornerShape(14.dp))
                    .border(1.dp, LabColors.Accel.copy(alpha = 0.65f), RoundedCornerShape(14.dp))
                    .padding(12.dp),
                verticalArrangement = Arrangement.spacedBy(4.dp)
            ) {
                Text("Tapped Pixel → Back-Projected 3D Bearing Ray", color = LabColors.Accel, fontSize = 12.sp, fontWeight = FontWeight.Bold)
                Text(
                    text = "Pixel (u, v)    = (${"%.0f".format(tapPx!!.x)}, ${"%.0f".format(tapPx!!.y)}) px",
                    color = LabColors.TextPrimary, fontSize = 11.5.sp, fontFamily = FontFamily.Monospace
                )
                Text(
                    text = "Normalized K⁻¹ũ = (${"%+.3f".format(norm.x)}, ${"%+.3f".format(norm.y)}, 1.000)",
                    color = LabColors.Gyro, fontSize = 11.5.sp, fontFamily = FontFamily.Monospace
                )
                Text(
                    text = "Unit Ray d̂_C    = (${"%+.3f".format(ray.x)}, ${"%+.3f".format(ray.y)}, ${"%+.3f".format(ray.z)}) • α = ${"%.1f".format(angleDeg)}°",
                    color = LabColors.Accent, fontSize = 11.5.sp, fontFamily = FontFamily.Monospace
                )
            }
        }

        // Live Robotics Lens Controls (Manual Focus Lock + OIS)
        Column(
            modifier = Modifier
                .fillMaxWidth()
                .background(LabColors.Surface, RoundedCornerShape(14.dp))
                .border(1.dp, LabColors.Border, RoundedCornerShape(14.dp))
                .padding(14.dp),
            verticalArrangement = Arrangement.spacedBy(10.dp)
        ) {
            Text("Robotics Lens Controls (Camera2)", color = LabColors.Accent, fontSize = 13.sp, fontWeight = FontWeight.Bold)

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
                    Text("Manual Focus Lock (AF OFF)", color = LabColors.TextPrimary, fontSize = 12.5.sp, fontWeight = FontWeight.SemiBold)
                    Text(
                        text = if (profile.supportsManualFocus) "Locks focal length K against focus breathing" else "Manual focus not supported on this lens",
                        color = LabColors.TextSecondary, fontSize = 11.sp
                    )
                }
                Switch(
                    checked = manualFocus,
                    enabled = profile.supportsManualFocus,
                    onCheckedChange = onManualFocusChange,
                    colors = SwitchDefaults.colors(checkedTrackColor = LabColors.Accent)
                )
            }

            if (manualFocus && profile.supportsManualFocus) {
                val distLabel = if (focusDiopters < 0.05f) "∞ (Infinity)" else "${"%.2f".format(1.0 / focusDiopters)} m"
                ParamSlider(
                    label = "Focus Distance ($distLabel)",
                    valueText = "${"%.2f".format(focusDiopters)} D",
                    value = focusDiopters,
                    range = 0f..profile.minFocusDiopters.coerceAtLeast(1f),
                    color = LabColors.Accent,
                    onValueChange = onFocusDioptersChange
                )
            }

            if (profile.supportsOis) {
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
                        Text("Optical Image Stabilization (OIS)", color = LabColors.TextPrimary, fontSize = 12.5.sp, fontWeight = FontWeight.SemiBold)
                        Text("Keep OFF for rigid principal point (c_x, c_y)", color = LabColors.TextSecondary, fontSize = 11.sp)
                    }
                    Switch(
                        checked = oisEnabled,
                        onCheckedChange = onOisChange,
                        colors = SwitchDefaults.colors(checkedTrackColor = LabColors.Accel)
                    )
                }
            }

            // Hardware Intrinsics Summary Box
            Column(
                modifier = Modifier
                    .fillMaxWidth()
                    .background(LabColors.Background, RoundedCornerShape(10.dp))
                    .border(1.dp, LabColors.Border, RoundedCornerShape(10.dp))
                    .padding(10.dp),
                verticalArrangement = Arrangement.spacedBy(3.dp)
            ) {
                val kFull = profile.intrinsicsFullArray
                Text(
                    text = if (profile.hasFactoryIntrinsics) "Factory K (LENS_INTRINSIC_CALIBRATION)" else "Geometric K (from focal length & CMOS size)",
                    color = LabColors.Gyro, fontSize = 11.sp, fontWeight = FontWeight.SemiBold
                )
                Text(
                    text = "fx = ${"%.1f".format(kFull.fx)}, fy = ${"%.1f".format(kFull.fy)} px • cx = ${"%.1f".format(kFull.cx)}, cy = ${"%.1f".format(kFull.cy)}",
                    color = LabColors.TextPrimary, fontSize = 11.sp, fontFamily = FontFamily.Monospace
                )
                Text(
                    text = "Sensor ${"%.2f".format(profile.sensorWidthMm)}×${"%.2f".format(profile.sensorHeightMm)} mm • ${profile.pixelArrayWidth}×${profile.pixelArrayHeight} px • f = ${"%.2f".format(profile.focalLengthMm)} mm",
                    color = LabColors.TextSecondary, fontSize = 10.5.sp, fontFamily = FontFamily.Monospace
                )
                Text(
                    text = "FOV ${"%.1f".format(kFull.hfovDeg())}° × ${"%.1f".format(kFull.vfovDeg())}° • IMU Clock Sync: ${if (profile.timestampSyncedToImu) "YES (CLOCK_BOOTTIME)" else "UNKNOWN"}",
                    color = if (profile.timestampSyncedToImu) LabColors.Success else LabColors.Accel,
                    fontSize = 10.5.sp,
                    fontFamily = FontFamily.Monospace
                )
            }
        }
        Spacer(modifier = Modifier.height(14.dp))
    }
}

@Composable
private fun ParamSlider(
    label: String,
    valueText: String,
    value: Float,
    range: ClosedFloatingPointRange<Float>,
    color: Color,
    onValueChange: (Float) -> Unit
) {
    Column(verticalArrangement = Arrangement.spacedBy(0.dp)) {
        Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.SpaceBetween) {
            Text(label, color = LabColors.TextSecondary, fontSize = 11.5.sp)
            Text(valueText, color = color, fontSize = 11.5.sp, fontFamily = FontFamily.Monospace, fontWeight = FontWeight.Bold)
        }
        Slider(
            value = value,
            onValueChange = onValueChange,
            valueRange = range,
            colors = SliderDefaults.colors(thumbColor = color, activeTrackColor = color, inactiveTrackColor = LabColors.Border)
        )
    }
}

@Composable
private fun MetricTag(label: String, value: String, color: Color) {
    Column(horizontalAlignment = Alignment.CenterHorizontally) {
        Text(label, color = LabColors.TextSecondary, fontSize = 10.sp)
        Text(value, color = color, fontSize = 13.sp, fontFamily = FontFamily.Monospace, fontWeight = FontWeight.Bold)
    }
}
