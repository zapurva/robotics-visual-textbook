package com.robotics.textbook.math

import org.junit.Assert.assertEquals
import org.junit.Test

class QuatTest {

    @Test
    fun quatAndSO3AgreeOnVectorRotation() {
        val phi = Vec3(0.6, -0.4, 0.9)
        val v = Vec3(1.5, -2.0, 0.7)
        val q = Quat.exp(phi)
        val r = SO3.exp(phi)

        assertEquals(0.0, (q.rotate(v) - (r * v)).norm(), 1e-12)
        assertEquals(0.0, (q.toSO3().matrix - r.matrix).frobeniusNormSq(), 1e-12)

        val qBack = Quat.fromSO3(r)
        assertEquals(0.0, (qBack.toSO3().matrix - r.matrix).frobeniusNormSq(), 1e-12)
    }

    @Test
    fun quatExpLogRoundTrip() {
        val phi = Vec3(-0.7, 0.3, 1.2)
        val q = Quat.exp(phi)
        assertEquals(0.0, (q.log() - phi).norm(), 1e-12)
    }
}
