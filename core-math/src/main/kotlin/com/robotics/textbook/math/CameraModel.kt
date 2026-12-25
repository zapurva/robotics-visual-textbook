package com.robotics.textbook.math

import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.atan
import kotlin.math.sqrt

/** Immutable 2D vector for image pixel or normalized image-plane coordinates. */
data class Vec2(val x: Double, val y: Double) {
    operator fun plus(o: Vec2) = Vec2(x + o.x, y + o.y)
    operator fun minus(o: Vec2) = Vec2(x - o.x, y - o.y)
    operator fun times(s: Double) = Vec2(x * s, y * s)
    operator fun div(s: Double) = Vec2(x / s, y / s)
    fun normSq(): Double = x * x + y * y
    fun norm(): Double = sqrt(normSq())

    companion object {
        val ZERO = Vec2(0.0, 0.0)
    }
}

/**
 * Brown-Conrady radial (k1, k2, k3) and tangential (p1, p2) lens distortion model
 * acting on normalized camera image-plane coordinates (x_n = X/Z, y_n = Y/Z).
 */
data class DistortionCoeffs(
    val k1: Double = 0.0,
    val k2: Double = 0.0,
    val p1: Double = 0.0,
    val p2: Double = 0.0,
    val k3: Double = 0.0
) {
    val isZero: Boolean
        get() = k1 == 0.0 && k2 == 0.0 && p1 == 0.0 && p2 == 0.0 && k3 == 0.0

    /** Forward distortion map (x_n, y_n) -> (x_d, y_d). */
    fun distortNormalized(xn: Double, yn: Double): Vec2 {
        val r2 = xn * xn + yn * yn
        val r4 = r2 * r2
        val r6 = r4 * r2
        val radial = 1.0 + k1 * r2 + k2 * r4 + k3 * r6

        val xy = xn * yn
        val xd = xn * radial + 2.0 * p1 * xy + p2 * (r2 + 2.0 * xn * xn)
        val yd = yn * radial + p1 * (r2 + 2.0 * yn * yn) + 2.0 * p2 * xy
        return Vec2(xd, yd)
    }

    /**
     * Exact inverse distortion map (x_d, y_d) -> (x_n, y_n) via 2D Newton-Raphson iteration
     * using the analytical 2x2 Jacobian of the Brown-Conrady model.
     */
    fun undistortNormalized(xd: Double, yd: Double, maxIterations: Int = 12): Vec2 {
        if (isZero) return Vec2(xd, yd)
        var x = xd
        var y = yd

        for (iter in 0 until maxIterations) {
            val r2 = x * x + y * y
            val r4 = r2 * r2
            val r6 = r4 * r2
            val rad = 1.0 + k1 * r2 + k2 * r4 + k3 * r6
            val dRadDr2 = k1 + 2.0 * k2 * r2 + 3.0 * k3 * r4

            val fx = x * rad + 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x) - xd
            val fy = y * rad + p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y - yd
            if (fx * fx + fy * fy < 1e-22) break

            // Exact 2x2 Jacobian J = d(x_d, y_d) / d(x, y)
            val j00 = rad + 2.0 * x * x * dRadDr2 + 2.0 * p1 * y + 6.0 * p2 * x
            val j01 = 2.0 * x * y * dRadDr2 + 2.0 * p1 * x + 2.0 * p2 * y
            val j10 = 2.0 * x * y * dRadDr2 + 2.0 * p1 * x + 2.0 * p2 * y
            val j11 = rad + 2.0 * y * y * dRadDr2 + 6.0 * p1 * y + 2.0 * p2 * x

            val det = j00 * j11 - j01 * j10
            if (abs(det) < 1e-12) break

            val dx = (j11 * fx - j01 * fy) / det
            val dy = (-j10 * fx + j00 * fy) / det
            x -= dx
            y -= dy
            if (dx * dx + dy * dy < 1e-22) break
        }
        return Vec2(x, y)
    }

    companion object {
        val ZERO = DistortionCoeffs()
    }
}

/**
 * Pinhole camera intrinsic calibration matrix K:
 *   K = [ fx   0  cx ]
 *       [  0  fy  cy ]
 *       [  0   0   1 ]
 */
data class CameraIntrinsics(
    val fx: Double,
    val fy: Double,
    val cx: Double,
    val cy: Double,
    val width: Int,
    val height: Int
) {
    fun kMatrix(): Mat3 = Mat3(
        fx, 0.0, cx,
        0.0, fy, cy,
        0.0, 0.0, 1.0
    )

    fun kInverse(): Mat3 = Mat3(
        1.0 / fx, 0.0, -cx / fx,
        0.0, 1.0 / fy, -cy / fy,
        0.0, 0.0, 1.0
    )

    fun hfovDeg(): Double = 2.0 * atan(width / (2.0 * fx)) * 180.0 / PI

    fun vfovDeg(): Double = 2.0 * atan(height / (2.0 * fy)) * 180.0 / PI

    /** Ideal pinhole projection from camera frame {C} (Z_C > 0) to pixel coordinates (u, v). */
    fun projectIdeal(pCam: Vec3): Vec2? {
        if (pCam.z <= 1e-6) return null
        val xn = pCam.x / pCam.z
        val yn = pCam.y / pCam.z
        return Vec2(fx * xn + cx, fy * yn + cy)
    }

    /** Full camera projection including Brown-Conrady radial & tangential distortion. */
    fun projectDistorted(pCam: Vec3, dist: DistortionCoeffs = DistortionCoeffs.ZERO): Vec2? {
        if (pCam.z <= 1e-6) return null
        val xn = pCam.x / pCam.z
        val yn = pCam.y / pCam.z
        val d = dist.distortNormalized(xn, yn)
        return Vec2(fx * d.x + cx, fy * d.y + cy)
    }

    /** Projects a 3D world point through extrinsic pose T_CW = [R_CW | t_CW] and intrinsics/distortion. */
    fun projectWorld(
        pWorld: Vec3,
        tCamWorld: SE3,
        dist: DistortionCoeffs = DistortionCoeffs.ZERO
    ): Vec2? = projectDistorted(tCamWorld * pWorld, dist)

    /** Back-projects a pixel (u, v) to ideal normalized image-plane coordinates (x_n, y_n). */
    fun unprojectToNormalized(pixel: Vec2, dist: DistortionCoeffs = DistortionCoeffs.ZERO): Vec2 {
        val xd = (pixel.x - cx) / fx
        val yd = (pixel.y - cy) / fy
        return dist.undistortNormalized(xd, yd)
    }

    /** Back-projects a pixel (u, v) to a unit 3D ray d_C in camera coordinates (+Z forward). */
    fun unprojectToUnitRay(pixel: Vec2, dist: DistortionCoeffs = DistortionCoeffs.ZERO): Vec3 {
        val n = unprojectToNormalized(pixel, dist)
        return Vec3(n.x, n.y, 1.0).normalized()
    }

    /**
     * Computes the 4 image-plane frustum corners at depth [depth] in world coordinates for 3D rendering:
     * returns [topLeft, topRight, bottomRight, bottomLeft].
     */
    fun frustumCornersWorld(tWorldCam: SE3, depth: Double): List<Vec3> {
        val cornersPx = listOf(
            Vec2(0.0, 0.0),
            Vec2(width.toDouble(), 0.0),
            Vec2(width.toDouble(), height.toDouble()),
            Vec2(0.0, height.toDouble())
        )
        return cornersPx.map { px ->
            val n = unprojectToNormalized(px)
            tWorldCam * Vec3(n.x * depth, n.y * depth, depth)
        }
    }

    companion object {
        /** Computes pinhole intrinsics K from physical lens focal length (mm) and CMOS sensor dimensions (mm). */
        fun fromFocalMm(
            focalMm: Double,
            sensorWidthMm: Double,
            sensorHeightMm: Double,
            widthPx: Int,
            heightPx: Int
        ): CameraIntrinsics {
            val fx = focalMm * widthPx / sensorWidthMm.coerceAtLeast(1e-3)
            val fy = focalMm * heightPx / sensorHeightMm.coerceAtLeast(1e-3)
            return CameraIntrinsics(
                fx = fx,
                fy = fy,
                cx = widthPx * 0.5,
                cy = heightPx * 0.5,
                width = widthPx,
                height = heightPx
            )
        }
    }
}
