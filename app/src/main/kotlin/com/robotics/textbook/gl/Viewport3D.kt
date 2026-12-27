package com.robotics.textbook.gl

import android.opengl.GLSurfaceView
import androidx.compose.foundation.gestures.awaitEachGesture
import androidx.compose.foundation.gestures.awaitFirstDown
import androidx.compose.foundation.gestures.calculatePan
import androidx.compose.foundation.gestures.calculateZoom
import androidx.compose.runtime.Composable
import androidx.compose.runtime.DisposableEffect
import androidx.compose.runtime.SideEffect
import androidx.compose.runtime.remember
import androidx.compose.ui.Modifier
import androidx.compose.ui.input.pointer.pointerInput
import androidx.compose.ui.input.pointer.positionChanged
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.viewinterop.AndroidView
import androidx.lifecycle.Lifecycle
import androidx.lifecycle.LifecycleEventObserver
import androidx.lifecycle.compose.LocalLifecycleOwner

/**
 * Reusable Compose wrapper around an OpenGL ES 3.0 GLSurfaceView with 24-bit depth buffer
 * and separated 1-finger drag-to-orbit / 2-finger pinch-to-zoom controls.
 */
@Composable
fun Viewport3D(
    sceneState: SceneState,
    renderer: GlSceneRenderer,
    modifier: Modifier = Modifier
) {
    val context = LocalContext.current
    val lifecycleOwner = LocalLifecycleOwner.current
    val density = context.resources.displayMetrics.density

    val glView = remember(renderer) {
        if (renderer.pointSizePx <= 0f) {
            renderer.pointSizePx = (density * 5.2f).coerceIn(8f, 24f)
        }
        GLSurfaceView(context).apply {
            setEGLContextClientVersion(3)
            setEGLConfigChooser(8, 8, 8, 8, 24, 0)
            setRenderer(renderer)
            renderMode = GLSurfaceView.RENDERMODE_WHEN_DIRTY
        }
    }

    SideEffect {
        renderer.sceneState = sceneState
        glView.requestRender()
    }

    DisposableEffect(lifecycleOwner, glView, renderer) {
        renderer.camera.onChanged = { glView.requestRender() }
        val observer = LifecycleEventObserver { _, event ->
            when (event) {
                Lifecycle.Event.ON_RESUME -> {
                    glView.onResume()
                    glView.requestRender()
                }
                Lifecycle.Event.ON_PAUSE -> glView.onPause()
                else -> Unit
            }
        }
        lifecycleOwner.lifecycle.addObserver(observer)
        onDispose {
            renderer.camera.onChanged = null
            lifecycleOwner.lifecycle.removeObserver(observer)
            glView.onPause()
        }
    }

    AndroidView(
        factory = { glView },
        modifier = modifier.pointerInput(renderer) {
            awaitEachGesture {
                awaitFirstDown(requireUnconsumed = false)
                do {
                    val event = awaitPointerEvent()
                    val pressedCount = event.changes.count { it.pressed }
                    if (pressedCount == 1) {
                        val pan = event.calculatePan()
                        if (pan.x != 0f || pan.y != 0f) {
                            renderer.camera.orbit(pan.x, pan.y)
                            event.changes.forEach { if (it.positionChanged()) it.consume() }
                        }
                    } else if (pressedCount >= 2) {
                        val zoom = event.calculateZoom()
                        if (zoom != 1f) {
                            renderer.camera.zoom(zoom)
                            event.changes.forEach { if (it.positionChanged()) it.consume() }
                        }
                    }
                } while (event.changes.any { it.pressed })
            }
        }
    )
}
