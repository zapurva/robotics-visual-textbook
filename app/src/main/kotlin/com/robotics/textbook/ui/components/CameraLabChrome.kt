package com.robotics.textbook.ui.components

import android.content.Context
import android.graphics.Bitmap
import android.graphics.SurfaceTexture
import android.os.Build
import android.view.Surface
import android.view.TextureView
import android.view.WindowManager
import androidx.compose.foundation.Canvas
import androidx.compose.foundation.Image
import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.gestures.detectDragGestures
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.BoxScope
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.aspectRatio
import androidx.compose.foundation.layout.defaultMinSize
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.selection.selectable
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material3.Slider
import androidx.compose.material3.SliderDefaults
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.DisposableEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.rememberUpdatedState
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.ImageBitmap
import androidx.compose.ui.graphics.Path
import androidx.compose.ui.graphics.drawscope.DrawScope
import androidx.compose.ui.graphics.drawscope.Stroke
import androidx.compose.ui.input.pointer.pointerInput
import androidx.compose.ui.layout.ContentScale
import androidx.compose.ui.platform.LocalConfiguration
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.platform.LocalView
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
import com.robotics.textbook.camera.Camera2Controller
import com.robotics.textbook.camera.CameraPermissionPromptCard
import com.robotics.textbook.camera.CameraPermissionState
import com.robotics.textbook.camera.displayRotationToDegrees
import com.robotics.textbook.gl.SceneTrail
import com.robotics.textbook.math.CameraIntrinsics
import com.robotics.textbook.math.GrayImage
import com.robotics.textbook.math.SE3
import com.robotics.textbook.math.Vec2
import com.robotics.textbook.math.Vec3
import com.robotics.textbook.ui.theme.LabColors
import kotlin.math.hypot

/**
 * Reads the current display rotation in degrees (0, 90, 180, 270) so Camera2 preview transforms,
 * intrinsics, and R_CB stay accurate on tablets and unfolded foldables where portrait orientation
 * locks may be overridden by the OS.
 */
@Composable
fun rememberDisplayRotationDegrees(): Int {
    val view = LocalView.current
    val context = LocalContext.current
    val config = LocalConfiguration.current
    return remember(view, context, config.orientation, config.screenWidthDp, config.screenHeightDp) {
        val surfaceRot = view.display?.rotation ?: run {
            if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.R) {
                runCatching { context.display?.rotation }.getOrNull()
            } else {
                @Suppress("DEPRECATION")
                (context.getSystemService(Context.WINDOW_SERVICE) as? WindowManager)?.defaultDisplay?.rotation
            }
        } ?: Surface.ROTATION_0
        displayRotationToDegrees(surfaceRot)
    }
}

/**
 * Reusable permission gate for Track 2 live Camera2 labs: renders [CameraPermissionPromptCard]
 * until permission is granted, then displays [content].
 */
@Composable
fun CameraPermissionGate(
    permissionState: CameraPermissionState,
    description: String,
    modifier: Modifier = Modifier,
    content: @Composable () -> Unit
) {
    if (!permissionState.hasPermission) {
        Box(modifier = modifier.fillMaxWidth()) {
            CameraPermissionPromptCard(
                description = description,
                permissionState = permissionState
            )
        }
    } else {
        content()
    }
}

/**
 * Shared live Camera2 TextureView surface with lifecycle-bound start/stop, display-rotation-aware
 * uniform center-crop transform matching [CameraHardwareProfile.intrinsicsForDisplay], and a
 * composable HUD overlay slot.
 */
@Composable
fun Camera2PreviewSurface(
    controller: Camera2Controller,
    shouldStream: Boolean,
    modifier: Modifier = Modifier,
    enableYuvFrames: Boolean = false,
    displayRotationDeg: Int = rememberDisplayRotationDegrees(),
    borderColor: Color = LabColors.Border,
    onTextureViewReady: (TextureView) -> Unit = {},
    overlay: @Composable BoxScope.() -> Unit = {}
) {
    val lifecycleOwner = LocalLifecycleOwner.current
    var surfaceTexRef by remember { mutableStateOf<SurfaceTexture?>(null) }
    val latestOnReady by rememberUpdatedState(onTextureViewReady)
    val latestDisplayRot by rememberUpdatedState(displayRotationDeg)

    DisposableEffect(lifecycleOwner, shouldStream, enableYuvFrames) {
        val observer = LifecycleEventObserver { _, event ->
            when (event) {
                Lifecycle.Event.ON_RESUME -> {
                    val st = surfaceTexRef
                    if (shouldStream && st != null) {
                        controller.start(st, enableYuvFrames = enableYuvFrames)
                    }
                }
                Lifecycle.Event.ON_PAUSE -> controller.stop()
                else -> Unit
            }
        }
        lifecycleOwner.lifecycle.addObserver(observer)
        if (!shouldStream) {
            controller.stop()
        } else {
            val st = surfaceTexRef
            if (st != null) controller.start(st, enableYuvFrames = enableYuvFrames)
        }
        onDispose {
            lifecycleOwner.lifecycle.removeObserver(observer)
            controller.stop()
        }
    }

    Box(
        modifier = modifier
            .fillMaxWidth()
            .aspectRatio(3f / 4f)
            .clip(RoundedCornerShape(16.dp))
            .background(Color.Black)
            .border(1.dp, borderColor, RoundedCornerShape(16.dp))
    ) {
        AndroidView(
            modifier = Modifier.fillMaxSize(),
            factory = { ctx ->
                TextureView(ctx).apply {
                    latestOnReady(this)
                    surfaceTextureListener = object : TextureView.SurfaceTextureListener {
                        override fun onSurfaceTextureAvailable(surface: SurfaceTexture, w: Int, h: Int) {
                            surfaceTexRef = surface
                            setTransform(controller.profile.centerCropTransformMatrix(w, h, latestDisplayRot))
                            if (shouldStream) {
                                controller.start(surface, enableYuvFrames = enableYuvFrames)
                            }
                        }

                        override fun onSurfaceTextureSizeChanged(surface: SurfaceTexture, w: Int, h: Int) {
                            setTransform(controller.profile.centerCropTransformMatrix(w, h, latestDisplayRot))
                        }

                        override fun onSurfaceTextureDestroyed(surface: SurfaceTexture): Boolean {
                            surfaceTexRef = null
                            controller.stop()
                            return true
                        }

                        override fun onSurfaceTextureUpdated(surface: SurfaceTexture) = Unit
                    }
                }
            },
            update = { tv ->
                latestOnReady(tv)
                if (tv.width > 0 && tv.height > 0) {
                    tv.setTransform(controller.profile.centerCropTransformMatrix(tv.width, tv.height, displayRotationDeg))
                }
            }
        )
        overlay()
    }
}

/**
 * Shared 4-corner draggable quad overlay over a frozen camera frame (used by Ch 7 AR/Rectify
 * and Ch 8 Any-Plane / Guided Checkerboard calibration), with custom Canvas and HUD overlay hooks.
 */
@Composable
fun DraggableQuadOverlay(
    imageBitmap: ImageBitmap?,
    corners: List<Vec2>,
    onCornersChange: (List<Vec2>) -> Unit,
    activeHandle: Int,
    onActiveHandleChange: (Int) -> Unit,
    contentDescription: String,
    modifier: Modifier = Modifier,
    drawOuterQuad: Boolean = true,
    extraCanvasDraw: DrawScope.() -> Unit = {},
    overlayContent: @Composable BoxScope.() -> Unit = {}
) {
    val latestCorners by rememberUpdatedState(corners)
    val latestOnChange by rememberUpdatedState(onCornersChange)
    val latestActive by rememberUpdatedState(activeHandle)
    val latestOnActive by rememberUpdatedState(onActiveHandleChange)

    Box(
        modifier = modifier
            .fillMaxWidth()
            .aspectRatio(3f / 4f)
            .clip(RoundedCornerShape(16.dp))
            .border(1.dp, LabColors.Border, RoundedCornerShape(16.dp))
            .pointerInput(Unit) {
                detectDragGestures(
                    onDragStart = { start ->
                        var best = -1
                        var bestD = 125f
                        latestCorners.forEachIndexed { idx, c ->
                            val d = hypot(
                                (c.x * size.width).toFloat() - start.x,
                                (c.y * size.height).toFloat() - start.y
                            )
                            if (d < bestD) {
                                bestD = d
                                best = idx
                            }
                        }
                        latestOnActive(best)
                    },
                    onDragEnd = { latestOnActive(-1) },
                    onDragCancel = { latestOnActive(-1) },
                    onDrag = { change, drag ->
                        val i = latestActive
                        if (i in 0 until latestCorners.size && size.width > 0 && size.height > 0) {
                            change.consume()
                            val curList = latestCorners
                            val cur = curList[i]
                            val updated = curList.toMutableList()
                            updated[i] = Vec2(
                                (cur.x + drag.x / size.width).coerceIn(0.03, 0.97),
                                (cur.y + drag.y / size.height).coerceIn(0.03, 0.97)
                            )
                            latestOnChange(updated)
                        }
                    }
                )
            }
    ) {
        imageBitmap?.let { bmp ->
            Image(
                bitmap = bmp,
                contentDescription = contentDescription,
                contentScale = ContentScale.FillBounds,
                modifier = Modifier.fillMaxSize()
            )
        }

        Canvas(modifier = Modifier.fillMaxSize()) {
            if (drawOuterQuad && corners.size == 4) {
                for (i in 0 until 4) {
                    val a = corners[i]
                    val b = corners[(i + 1) % 4]
                    drawLine(
                        color = LabColors.Accent,
                        start = Offset((a.x * size.width).toFloat(), (a.y * size.height).toFloat()),
                        end = Offset((b.x * size.width).toFloat(), (b.y * size.height).toFloat()),
                        strokeWidth = 2.6f
                    )
                }
            }

            extraCanvasDraw()

            corners.forEachIndexed { idx, c ->
                val o = Offset((c.x * size.width).toFloat(), (c.y * size.height).toFloat())
                val dragging = idx == activeHandle
                drawCircle(
                    color = if (dragging) LabColors.Accent else LabColors.Accel,
                    radius = if (dragging) 22f else 15f,
                    center = o,
                    style = Stroke(3.5f)
                )
                drawCircle(LabColors.Background.copy(alpha = 0.7f), radius = 5f, center = o)
            }
        }

        overlayContent()
    }
}

/** Accessible 44dp segmented mode toggle with [Role.Tab] semantics for Track 2 labs. */
@Composable
fun <T> LabSegmentedControl(
    options: List<T>,
    selected: T,
    labelOf: (T) -> String,
    onSelect: (T) -> Unit,
    modifier: Modifier = Modifier,
    chipStyle: Boolean = false
) {
    if (chipStyle) {
        Row(modifier = modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(6.dp)) {
            options.forEach { item ->
                val sel = item == selected
                Box(
                    modifier = Modifier
                        .weight(1f)
                        .defaultMinSize(minHeight = 44.dp)
                        .clip(RoundedCornerShape(8.dp))
                        .background(if (sel) LabColors.Accent.copy(alpha = 0.2f) else LabColors.Surface)
                        .border(1.dp, if (sel) LabColors.Accent else LabColors.Border, RoundedCornerShape(8.dp))
                        .selectable(selected = sel, role = Role.Tab, onClick = { onSelect(item) })
                        .padding(horizontal = 4.dp, vertical = 6.dp),
                    contentAlignment = Alignment.Center
                ) {
                    Text(
                        text = labelOf(item),
                        color = if (sel) LabColors.Accent else LabColors.TextSecondary,
                        fontSize = 11.sp,
                        fontWeight = FontWeight.SemiBold,
                        maxLines = 1,
                        overflow = TextOverflow.Ellipsis
                    )
                }
            }
        }
    } else {
        Row(
            modifier = modifier
                .fillMaxWidth()
                .clip(RoundedCornerShape(10.dp))
                .background(LabColors.Surface)
                .border(1.dp, LabColors.Border, RoundedCornerShape(10.dp))
                .padding(3.dp),
            horizontalArrangement = Arrangement.spacedBy(4.dp)
        ) {
            options.forEach { item ->
                val sel = item == selected
                Box(
                    modifier = Modifier
                        .weight(1f)
                        .defaultMinSize(minHeight = 44.dp)
                        .clip(RoundedCornerShape(7.dp))
                        .background(if (sel) LabColors.Accent else Color.Transparent)
                        .selectable(selected = sel, role = Role.Tab, onClick = { onSelect(item) })
                        .padding(horizontal = 4.dp, vertical = 8.dp),
                    contentAlignment = Alignment.Center
                ) {
                    Text(
                        text = labelOf(item),
                        color = if (sel) LabColors.Background else LabColors.TextSecondary,
                        fontSize = 11.5.sp,
                        fontWeight = FontWeight.SemiBold,
                        maxLines = 1,
                        overflow = TextOverflow.Ellipsis
                    )
                }
            }
        }
    }
}

/** Shared labeled scientific parameter slider (label on left, bold monospace value on right). */
@Composable
fun LabSlider(
    label: String,
    valueLabel: String,
    value: Float,
    range: ClosedFloatingPointRange<Float>,
    color: Color,
    onValueChange: (Float) -> Unit,
    modifier: Modifier = Modifier
) {
    Column(modifier = modifier) {
        Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.SpaceBetween) {
            Text(label, color = LabColors.TextSecondary, fontSize = 11.sp)
            Text(
                text = valueLabel,
                color = color,
                fontSize = 11.sp,
                fontFamily = FontFamily.Monospace,
                fontWeight = FontWeight.Bold
            )
        }
        Slider(
            value = value,
            onValueChange = onValueChange,
            valueRange = range,
            colors = SliderDefaults.colors(thumbColor = color, activeTrackColor = color)
        )
    }
}

/** Shared optimization convergence sparkline (used for Ch 8 Schur-LM & Ch 10 Huber SE(3) PnP). */
@Composable
fun ConvergenceSparkline(
    title: String,
    history: List<Double>,
    modifier: Modifier = Modifier,
    lineColor: Color = LabColors.Success
) {
    val maxV = (history.maxOrNull() ?: 1.0).coerceAtLeast(0.1)
    val minV = 0.0
    Column(modifier = modifier, verticalArrangement = Arrangement.spacedBy(3.dp)) {
        Text(
            text = title,
            color = LabColors.TextSecondary,
            fontSize = 10.sp,
            fontFamily = FontFamily.Monospace
        )
        Canvas(
            modifier = Modifier
                .fillMaxWidth()
                .height(42.dp)
                .clip(RoundedCornerShape(8.dp))
                .background(LabColors.Background)
                .padding(horizontal = 8.dp, vertical = 6.dp)
        ) {
            if (history.isEmpty()) return@Canvas
            val path = Path()
            history.forEachIndexed { idx, v ->
                val x = (idx.toFloat() / (history.size - 1).coerceAtLeast(1)) * size.width
                val y = size.height - ((v - minV) / (maxV - minV)).toFloat() * (size.height - 6f) - 3f
                if (idx == 0) path.moveTo(x, y) else path.lineTo(x, y)
                drawCircle(lineColor, radius = 2.6f, center = Offset(x, y))
            }
            drawPath(path, color = lineColor, style = Stroke(width = 2.2f))
        }
    }
}

/** Converts an Android ARGB [Bitmap] into a normalized `[0, 1]` pure-Kotlin [GrayImage]. */
fun Bitmap.toGrayImage(): GrayImage {
    val w = width
    val h = height
    val px = IntArray(w * h)
    getPixels(px, 0, w, 0, 0, w, h)
    return GrayImage.fromArgbPixels(px, w, h)
}

/**
 * Appends the 5 wireframe [SceneTrail] segments (image-plane rectangle + 4 optical-center rays)
 * representing a calibrated 3D camera frustum in OpenGL world coordinates.
 */
fun MutableList<SceneTrail>.addCameraFrustum(
    intrinsics: CameraIntrinsics,
    poseWorldFromCam: SE3,
    depth: Double,
    r: Float,
    g: Float,
    b: Float,
    mapPoint: (Vec3) -> Vec3 = { it }
) {
    val corners = intrinsics.frustumCornersWorld(poseWorldFromCam, depth).map(mapPoint)
    val origin = mapPoint(poseWorldFromCam.translation)
    add(
        SceneTrail(
            points = listOf(corners[0], corners[1], corners[2], corners[3], corners[0]),
            r = r, g = g, b = b,
            breakJumpThreshold = 100.0,
            fadeAlongTrail = false
        )
    )
    corners.forEach { corner ->
        add(
            SceneTrail(
                points = listOf(origin, corner),
                r = r, g = g, b = b,
                breakJumpThreshold = 100.0,
                fadeAlongTrail = false
            )
        )
    }
}
