package com.robotics.textbook.camera

import com.robotics.textbook.math.CameraIntrinsics
import com.robotics.textbook.math.DistortionCoeffs
import com.robotics.textbook.math.SO3
import com.robotics.textbook.math.Vec3
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.PI

class CameraHardwareProfileTest {

    private val backProfile = CameraHardwareProfile(
        sensorOrientationDeg = 90,
        isFrontFacing = false,
        pixelArrayWidth = 4000,
        pixelArrayHeight = 3000,
        intrinsicsFullArray = CameraIntrinsics(
            fx = 3200.0,
            fy = 3180.0,
            cx = 2040.0,
            cy = 1480.0,
            width = 4000,
            height = 3000
        ),
        factoryDistortion = DistortionCoeffs(k1 = -0.15, k2 = 0.04, p1 = 0.002, p2 = -0.005)
    )

    @Test
    fun effectiveOrientationTracksAllFourDisplayRotations() {
        assertEquals(90, backProfile.effectiveDisplayOrientationDeg(0))
        assertEquals(0, backProfile.effectiveDisplayOrientationDeg(90))
        assertEquals(270, backProfile.effectiveDisplayOrientationDeg(180))
        assertEquals(180, backProfile.effectiveDisplayOrientationDeg(270))

        val frontProfile = backProfile.copy(sensorOrientationDeg = 270, isFrontFacing = true)
        assertEquals(270, frontProfile.effectiveDisplayOrientationDeg(0))
        assertEquals(0, frontProfile.effectiveDisplayOrientationDeg(90))
        assertEquals(90, frontProfile.effectiveDisplayOrientationDeg(180))
        assertEquals(180, frontProfile.effectiveDisplayOrientationDeg(270))
    }

    @Test
    fun intrinsicsAndDistortionTrackLandscapeDisplayRotation() {
        // In landscape-left (displayRotationDeg = 90), a 90-deg back sensor has effectiveOrient = 0 (landscape)
        val kLand = backProfile.intrinsicsForDisplay(viewW = 800, viewH = 600, displayRotationDeg = 90)
        assertEquals(3200.0 * 0.2, kLand.fx, 1e-9)
        assertEquals(3180.0 * 0.2, kLand.fy, 1e-9)
        assertEquals(2040.0 * 0.2, kLand.cx, 1e-9)
        assertEquals(1480.0 * 0.2, kLand.cy, 1e-9)

        // In portrait (displayRotationDeg = 0), fx/fy swap and cx = hArr - cy
        val kPort = backProfile.intrinsicsForDisplay(viewW = 600, viewH = 800, displayRotationDeg = 0)
        assertEquals(3180.0 * 0.2, kPort.fx, 1e-9)
        assertEquals(3200.0 * 0.2, kPort.fy, 1e-9)
        assertEquals((3000.0 - 1480.0) * 0.2, kPort.cx, 1e-9)
        assertEquals(2040.0 * 0.2, kPort.cy, 1e-9)

        // Tangential distortion rotates back to raw (p1, p2) when effectiveOrient == 0
        val dLand = backProfile.distortionForDisplay(displayRotationDeg = 90)
        assertEquals(0.002, dLand.p1, 1e-12)
        assertEquals(-0.005, dLand.p2, 1e-12)
    }

    @Test
    fun displayCameraFromImuRotationMatchesPhysicalAxesAcrossRotations() {
        // Portrait (0 deg): +X_C = +X_B, +Y_C = -Y_B, +Z_C = -Z_B
        val r0 = backProfile.displayCameraFromImuRotation(0)
        assertEquals(0.0, (r0 * Vec3.UNIT_X - Vec3.UNIT_X).norm(), 1e-12)
        assertEquals(0.0, (r0 * Vec3.UNIT_Y - Vec3(0.0, -1.0, 0.0)).norm(), 1e-12)
        assertEquals(0.0, (r0 * Vec3.UNIT_Z - Vec3(0.0, 0.0, -1.0)).norm(), 1e-12)

        // Landscape-left (90 deg CCW): screen +X = -Y_B, screen +Y = -X_B, +Z_C = -Z_B
        val r90 = backProfile.displayCameraFromImuRotation(90)
        assertEquals(0.0, (r90 * Vec3.UNIT_Y - Vec3(-1.0, 0.0, 0.0)).norm(), 1e-12)
        assertEquals(0.0, (r90 * Vec3.UNIT_X - Vec3(0.0, -1.0, 0.0)).norm(), 1e-12)
        assertEquals(0.0, (r90 * Vec3.UNIT_Z - Vec3(0.0, 0.0, -1.0)).norm(), 1e-12)

        // Composition with effectiveDisplayOrientationDeg must recover the invariant raw sensor frame!
        val rRawExpected = backProfile.rawSensorFromImuRotation()
        for (dispRot in listOf(0, 90, 180, 270)) {
            val effRad = -backProfile.effectiveDisplayOrientationDeg(dispRot) * PI / 180.0
            val rRawFromDisp = SO3.exp(Vec3(0.0, 0.0, effRad)) * backProfile.displayCameraFromImuRotation(dispRot)
            val err = (rRawExpected.inverse() * rRawFromDisp).log().norm()
            assertTrue("Invariant raw sensor rotation failed for dispRot=$dispRot (err=$err)", err < 1e-10)
        }
    }
}
