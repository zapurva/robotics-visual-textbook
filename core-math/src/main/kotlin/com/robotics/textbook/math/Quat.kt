package com.robotics.textbook.math

import kotlin.math.abs
import kotlin.math.acos
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * Unit quaternion in Hamilton convention: q = w + x i + y j + z k.
 */
data class Quat(val w: Double, val x: Double, val y: Double, val z: Double) {

    fun norm(): Double = sqrt(w * w + x * x + y * y + z * z)

    fun normalized(): Quat {
        val n = norm()
        return if (n > 1e-12) Quat(w / n, x / n, y / n, z / n) else IDENTITY
    }

    fun conjugate(): Quat = Quat(w, -x, -y, -z)

    fun inverse(): Quat = conjugate()

    operator fun times(o: Quat): Quat = Quat(
        w * o.w - x * o.x - y * o.y - z * o.z,
        w * o.x + x * o.w + y * o.z - z * o.y,
        w * o.y - x * o.z + y * o.w + z * o.x,
        w * o.z + x * o.y - y * o.x + z * o.w
    )

    /** Rotates a 3D vector v via q * (0, v) * q^*. */
    fun rotate(v: Vec3): Vec3 {
        val qv = Vec3(x, y, z)
        val t = (qv cross v) * 2.0
        return v + t * w + (qv cross t)
    }

    fun toSO3(): SO3 {
        val q = normalized()
        val ww = q.w * q.w
        val xx = q.x * q.x
        val yy = q.y * q.y
        val zz = q.z * q.z
        val wx = q.w * q.x
        val wy = q.w * q.y
        val wz = q.w * q.z
        val xy = q.x * q.y
        val xz = q.x * q.z
        val yz = q.y * q.z

        return SO3(
            Mat3(
                ww + xx - yy - zz, 2.0 * (xy - wz), 2.0 * (xz + wy),
                2.0 * (xy + wz), ww - xx + yy - zz, 2.0 * (yz - wx),
                2.0 * (xz - wy), 2.0 * (yz + wx), ww - xx - yy + zz
            )
        )
    }

    fun log(): Vec3 {
        val q = if (w < 0.0) Quat(-w, -x, -y, -z) else this
        val v = Vec3(q.x, q.y, q.z)
        val vNorm = v.norm()
        return when {
            vNorm < 1e-8 && q.w > 0.0 -> {
                val ratio = vNorm / q.w
                v * ((2.0 / q.w) * (1.0 - (ratio * ratio) / 3.0))
            }
            vNorm < 1e-12 -> Vec3.ZERO
            else -> {
                val halfTheta = atan2(vNorm, q.w)
                v * (2.0 * halfTheta / vNorm)
            }
        }
    }

    fun slerp(target: Quat, t: Double): Quat {
        var dot = w * target.w + x * target.x + y * target.y + z * target.z
        val q2 = if (dot < 0.0) {
            dot = -dot
            Quat(-target.w, -target.x, -target.y, -target.z)
        } else {
            target
        }
        if (dot > 0.9995) {
            return Quat(
                w + t * (q2.w - w),
                x + t * (q2.x - x),
                y + t * (q2.y - y),
                z + t * (q2.z - z)
            ).normalized()
        }
        val theta0 = acos(dot.coerceIn(-1.0, 1.0))
        val sinTheta0 = sin(theta0)
        val s0 = sin((1.0 - t) * theta0) / sinTheta0
        val s1 = sin(t * theta0) / sinTheta0
        return Quat(
            s0 * w + s1 * q2.w,
            s0 * x + s1 * q2.x,
            s0 * y + s1 * q2.y,
            s0 * z + s1 * q2.z
        ).normalized()
    }

    companion object {
        val IDENTITY = Quat(1.0, 0.0, 0.0, 0.0)

        fun exp(phi: Vec3): Quat {
            val halfNorm = 0.5 * phi.norm()
            return if (halfNorm < 1e-8) {
                Quat(1.0, 0.5 * phi.x, 0.5 * phi.y, 0.5 * phi.z).normalized()
            } else {
                val s = sin(halfNorm) / (2.0 * halfNorm)
                Quat(cos(halfNorm), phi.x * s, phi.y * s, phi.z * s)
            }
        }

        /** Shepperd's method converting a rotation matrix to a Hamilton unit quaternion. */
        fun fromSO3(r: SO3): Quat {
            val m = r.matrix
            val tr = m.trace()
            return when {
                tr > 0.0 -> {
                    val s = sqrt(tr + 1.0) * 2.0
                    Quat(0.25 * s, (m.m21 - m.m12) / s, (m.m02 - m.m20) / s, (m.m10 - m.m01) / s)
                }
                m.m00 > m.m11 && m.m00 > m.m22 -> {
                    val s = sqrt(1.0 + m.m00 - m.m11 - m.m22) * 2.0
                    Quat((m.m21 - m.m12) / s, 0.25 * s, (m.m01 + m.m10) / s, (m.m02 + m.m20) / s)
                }
                m.m11 > m.m22 -> {
                    val s = sqrt(1.0 + m.m11 - m.m00 - m.m22) * 2.0
                    Quat((m.m02 - m.m20) / s, (m.m01 + m.m10) / s, 0.25 * s, (m.m12 + m.m21) / s)
                }
                else -> {
                    val s = sqrt(1.0 + m.m22 - m.m00 - m.m11) * 2.0
                    Quat((m.m10 - m.m01) / s, (m.m02 + m.m20) / s, (m.m12 + m.m21) / s, 0.25 * s)
                }
            }.let { q ->
                if (abs(q.w) < 1e-12) q.normalized() else q.normalized()
            }
        }
    }
}
