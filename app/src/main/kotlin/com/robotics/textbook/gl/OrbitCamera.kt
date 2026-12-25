package com.robotics.textbook.gl

import android.opengl.Matrix
import com.robotics.textbook.math.Vec3
import kotlin.math.PI
import kotlin.math.cos
import kotlin.math.sin

/**
 * Right-handed Z-up spherical orbit camera for inspecting 3D robotics frames and vectors.
 */
class OrbitCamera(
    var azimuthRad: Float = (-55.0 * PI / 180.0).toFloat(),
    var elevationRad: Float = (28.0 * PI / 180.0).toFloat(),
    var distance: Float = 4.2f
) {
    private val viewMatrix = FloatArray(16)
    private val projMatrix = FloatArray(16)

    @Volatile
    var onChanged: (() -> Unit)? = null

    @Synchronized
    fun orbit(deltaX: Float, deltaY: Float) {
        azimuthRad -= deltaX * 0.008f
        elevationRad = (elevationRad + deltaY * 0.008f).coerceIn(-MAX_ELEV, MAX_ELEV)
        onChanged?.invoke()
    }

    @Synchronized
    fun zoom(zoomFactor: Float) {
        if (zoomFactor > 0.01f) {
            distance = (distance / zoomFactor).coerceIn(MIN_DIST, MAX_DIST)
            onChanged?.invoke()
        }
    }

    @Synchronized
    fun reset() {
        azimuthRad = (-55.0 * PI / 180.0).toFloat()
        elevationRad = (28.0 * PI / 180.0).toFloat()
        distance = 4.2f
        onChanged?.invoke()
    }

    @Synchronized
    fun eyePosition(): Vec3 {
        val cosE = cos(elevationRad).toDouble()
        val dist = distance.toDouble()
        return Vec3(
            dist * cosE * cos(azimuthRad).toDouble(),
            dist * cosE * sin(azimuthRad).toDouble(),
            dist * sin(elevationRad).toDouble()
        )
    }

    /** Writes the 4x4 View-Projection matrix into caller-provided [outMatrix] with zero heap allocation. */
    @Synchronized
    fun computeViewProjection(aspectRatio: Float, outMatrix: FloatArray) {
        val cosE = cos(elevationRad)
        val eyeX = distance * cosE * cos(azimuthRad)
        val eyeY = distance * cosE * sin(azimuthRad)
        val eyeZ = distance * sin(elevationRad)

        Matrix.setLookAtM(
            viewMatrix, 0,
            eyeX, eyeY, eyeZ,
            0f, 0f, 0f,
            0f, 0f, 1f
        )
        Matrix.perspectiveM(projMatrix, 0, 45f, aspectRatio.coerceAtLeast(0.1f), 0.5f, 50f)
        Matrix.multiplyMM(outMatrix, 0, projMatrix, 0, viewMatrix, 0)
    }

    companion object {
        private const val MAX_ELEV = 1.48f // ~85 deg
        private const val MIN_DIST = 1.8f
        private const val MAX_DIST = 12.0f
    }
}
