package com.robotics.textbook.sensors

import android.content.Context
import android.hardware.Sensor
import android.hardware.SensorEvent
import android.hardware.SensorEventListener
import android.hardware.SensorManager
import com.robotics.textbook.diagnostics.CrashStore
import com.robotics.textbook.math.Mat3
import com.robotics.textbook.math.SO3
import com.robotics.textbook.math.Vec3
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow

/**
 * Streams hardware Accelerometer, Gyroscope, Magnetometer, and Rotation Vector sensors.
 * High-rate events update internal buffers immediately while UI snapshots emit at ~50 Hz.
 */
class ImuSensorHub(
    context: Context,
    private val samplingDelay: Int = SensorManager.SENSOR_DELAY_GAME,
    private val onGyroSample: ((timestampNs: Long, omega: Vec3) -> Unit)? = null
) : SensorEventListener {

    private val sensorManager = context.getSystemService(Context.SENSOR_SERVICE) as SensorManager

    private val accelSensor = sensorManager.getDefaultSensor(Sensor.TYPE_ACCELEROMETER)
    private val gyroSensor = sensorManager.getDefaultSensor(Sensor.TYPE_GYROSCOPE)
    private val magSensor = sensorManager.getDefaultSensor(Sensor.TYPE_MAGNETIC_FIELD)
    private val rotSensor = sensorManager.getDefaultSensor(Sensor.TYPE_ROTATION_VECTOR)
        ?: sensorManager.getDefaultSensor(Sensor.TYPE_GAME_ROTATION_VECTOR)

    private val accelBuf = Vec3RingBuffer(PLOT_WINDOW)
    private val gyroBuf = Vec3RingBuffer(PLOT_WINDOW)
    private val magBuf = Vec3RingBuffer(PLOT_WINDOW)

    @Volatile private var latestAccel = Vec3(0.0, 0.0, 9.81)
    @Volatile private var latestGyro = Vec3.ZERO
    @Volatile private var latestMag = Vec3(0.0, 25.0, -40.0)
    @Volatile private var latestRot = SO3.IDENTITY

    private var lastAccelNs = 0L
    private var lastGyroNs = 0L
    private var lastMagNs = 0L
    private var accelHz = 0.0
    private var gyroHz = 0.0
    private var magHz = 0.0

    private var lastEmitNs = 0L
    @Volatile var paused: Boolean = false

    private val rotMatrixBuf = FloatArray(9)

    private val _snapshot = MutableStateFlow(SensorSnapshot())
    val snapshot: StateFlow<SensorSnapshot> = _snapshot.asStateFlow()

    fun start() {
        val registered = mutableListOf<String>()
        accelSensor?.let {
            sensorManager.registerListener(this, it, samplingDelay)
            registered.add("Accel")
        }
        gyroSensor?.let {
            sensorManager.registerListener(this, it, samplingDelay)
            registered.add("Gyro")
        }
        magSensor?.let {
            sensorManager.registerListener(this, it, samplingDelay)
            registered.add("Mag")
        }
        rotSensor?.let {
            sensorManager.registerListener(this, it, samplingDelay)
            registered.add("RotVec")
        }
        CrashStore.logInfo("Sensors", "Started listeners (delay=$samplingDelay): ${registered.joinToString(", ")}")
    }

    fun stop() {
        sensorManager.unregisterListener(this)
        CrashStore.logInfo("Sensors", "Stopped listeners")
    }

    override fun onSensorChanged(event: SensorEvent) {
        if (paused) return
        val ts = event.timestamp

        when (event.sensor.type) {
            Sensor.TYPE_ACCELEROMETER -> {
                val v = Vec3(event.values[0].toDouble(), event.values[1].toDouble(), event.values[2].toDouble())
                latestAccel = v
                accelBuf.add(v)
                accelHz = smoothHz(accelHz, lastAccelNs, ts)
                lastAccelNs = ts
            }
            Sensor.TYPE_GYROSCOPE -> {
                val v = Vec3(event.values[0].toDouble(), event.values[1].toDouble(), event.values[2].toDouble())
                latestGyro = v
                gyroBuf.add(v)
                gyroHz = smoothHz(gyroHz, lastGyroNs, ts)
                lastGyroNs = ts
                onGyroSample?.invoke(ts, v)
            }
            Sensor.TYPE_MAGNETIC_FIELD -> {
                val v = Vec3(event.values[0].toDouble(), event.values[1].toDouble(), event.values[2].toDouble())
                latestMag = v
                magBuf.add(v)
                magHz = smoothHz(magHz, lastMagNs, ts)
                lastMagNs = ts
            }
            Sensor.TYPE_ROTATION_VECTOR, Sensor.TYPE_GAME_ROTATION_VECTOR -> {
                SensorManager.getRotationMatrixFromVector(rotMatrixBuf, event.values)
                // Row-major 3x3 rotation matrix mapping body frame -> world ENU frame
                latestRot = SO3(
                    Mat3(
                        rotMatrixBuf[0].toDouble(), rotMatrixBuf[1].toDouble(), rotMatrixBuf[2].toDouble(),
                        rotMatrixBuf[3].toDouble(), rotMatrixBuf[4].toDouble(), rotMatrixBuf[5].toDouble(),
                        rotMatrixBuf[6].toDouble(), rotMatrixBuf[7].toDouble(), rotMatrixBuf[8].toDouble()
                    )
                )
            }
        }

        // Throttle Compose snapshot emissions to ~50 Hz
        if (ts - lastEmitNs >= EMIT_INTERVAL_NS) {
            lastEmitNs = ts
            _snapshot.value = SensorSnapshot(
                accel = latestAccel,
                gyro = latestGyro,
                mag = latestMag,
                worldRotation = latestRot,
                accelHz = accelHz,
                gyroHz = gyroHz,
                magHz = magHz,
                accelHistory = accelBuf.snapshot(),
                gyroHistory = gyroBuf.snapshot(),
                magHistory = magBuf.snapshot()
            )
        }
    }

    override fun onAccuracyChanged(sensor: Sensor?, accuracy: Int) {
        // No-op in v0.1; magnetometer accuracy will be surfaced in Chapter 3 calibration.
    }

    private fun smoothHz(prevHz: Double, prevTs: Long, currTs: Long): Double {
        if (prevTs == 0L || currTs <= prevTs) return prevHz
        val dtSec = (currTs - prevTs) * 1e-9
        val instHz = (1.0 / dtSec).coerceIn(1.0, 2000.0)
        return if (prevHz == 0.0) instHz else 0.9 * prevHz + 0.1 * instHz
    }

    companion object {
        private const val PLOT_WINDOW = 160
        private const val EMIT_INTERVAL_NS = 20_000_000L // 50 Hz
    }
}
