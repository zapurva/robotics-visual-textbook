package com.robotics.textbook.sensors

import android.content.Context
import android.hardware.Sensor
import android.hardware.SensorEvent
import android.hardware.SensorEventListener
import android.hardware.SensorManager
import android.os.Handler
import android.os.HandlerThread
import android.os.Process
import android.os.SystemClock
import com.robotics.textbook.diagnostics.CrashStore
import com.robotics.textbook.math.Mat3
import com.robotics.textbook.math.SO3
import com.robotics.textbook.math.Vec3
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow

/**
 * Streams hardware Accelerometer, Gyroscope, Magnetometer, and Rotation Vector sensors
 * on a dedicated background [HandlerThread] to keep the Android Main Thread responsive.
 * Supports optional raw uncalibrated streams (exposing Android's internal bias estimates too),
 * channel filtering, and full-rate per-sample callbacks for integration, Allan variance, and filtering.
 */
class ImuSensorHub(
    context: Context,
    private val samplingDelay: Int = SensorManager.SENSOR_DELAY_GAME,
    private val useUncalibrated: Boolean = false,
    private val enabledChannels: Set<ImuSensorChannel> = ImuSensorChannel.entries.toSet(),
    private val recordHistory: Boolean = false,
    private val emitIntervalNs: Long = DEFAULT_EMIT_INTERVAL_NS,
    private val onAccelSample: ((timestampNs: Long, accel: Vec3) -> Unit)? = null,
    private val onGyroSample: ((timestampNs: Long, omega: Vec3) -> Unit)? = null,
    private val onMagSample: ((timestampNs: Long, mag: Vec3) -> Unit)? = null
) : SensorEventListener {

    private val sensorManager = context.getSystemService(Context.SENSOR_SERVICE) as SensorManager

    private val accelSensor = if (useUncalibrated) {
        sensorManager.getDefaultSensor(Sensor.TYPE_ACCELEROMETER_UNCALIBRATED)
            ?: sensorManager.getDefaultSensor(Sensor.TYPE_ACCELEROMETER)
    } else {
        sensorManager.getDefaultSensor(Sensor.TYPE_ACCELEROMETER)
    }

    private val gyroSensor = if (useUncalibrated) {
        sensorManager.getDefaultSensor(Sensor.TYPE_GYROSCOPE_UNCALIBRATED)
            ?: sensorManager.getDefaultSensor(Sensor.TYPE_GYROSCOPE)
    } else {
        sensorManager.getDefaultSensor(Sensor.TYPE_GYROSCOPE)
    }

    private val magSensor = if (useUncalibrated) {
        sensorManager.getDefaultSensor(Sensor.TYPE_MAGNETIC_FIELD_UNCALIBRATED)
            ?: sensorManager.getDefaultSensor(Sensor.TYPE_MAGNETIC_FIELD)
    } else {
        sensorManager.getDefaultSensor(Sensor.TYPE_MAGNETIC_FIELD)
    }

    private val rotSensor = sensorManager.getDefaultSensor(Sensor.TYPE_ROTATION_VECTOR)
        ?: sensorManager.getDefaultSensor(Sensor.TYPE_GAME_ROTATION_VECTOR)

    val hasAccel: Boolean = accelSensor != null
    val hasGyro: Boolean = gyroSensor != null
    val hasMag: Boolean = magSensor != null
    val hasRotVec: Boolean = rotSensor != null

    val usingUncalibratedGyro: Boolean = gyroSensor?.type == Sensor.TYPE_GYROSCOPE_UNCALIBRATED
    val usingUncalibratedMag: Boolean = magSensor?.type == Sensor.TYPE_MAGNETIC_FIELD_UNCALIBRATED

    @Volatile var androidGyroBias: Vec3 = Vec3.ZERO
        private set
    @Volatile var androidMagBias: Vec3 = Vec3.ZERO
        private set

    private val accelBuf = Vec3RingBuffer(PLOT_WINDOW)
    private val gyroBuf = Vec3RingBuffer(PLOT_WINDOW)
    private val magBuf = Vec3RingBuffer(PLOT_WINDOW)

    @Volatile private var latestAccel = Vec3(0.0, 0.0, 9.81)
    @Volatile private var latestGyro = Vec3.ZERO
    @Volatile private var latestMag = Vec3(0.0, 25.0, -40.0)
    @Volatile private var latestRot = SO3.IDENTITY

    @Volatile private var receivedAccel = false
    @Volatile private var receivedGyro = false
    @Volatile private var receivedMag = false

    private var lastAccelNs = 0L
    private var lastGyroNs = 0L
    private var lastMagNs = 0L
    private var accelHz = 0.0
    private var gyroHz = 0.0
    private var magHz = 0.0

    private var lastEmitElapsedNs = 0L
    @Volatile private var resetTimersPending = false
    @Volatile var paused: Boolean = false
        set(value) {
            val wasPaused = field
            field = value
            if (wasPaused && !value) {
                resetTimersPending = true
            }
        }

    private val lifecycleLock = Any()
    private var sensorThread: HandlerThread? = null

    private val rotMatrixBuf = FloatArray(9)

    private val _snapshot = MutableStateFlow(
        SensorSnapshot(
            hasAccel = hasAccel,
            hasGyro = hasGyro,
            hasMag = hasMag,
            hasRotVec = hasRotVec
        )
    )
    val snapshot: StateFlow<SensorSnapshot> = _snapshot.asStateFlow()

    private fun clearTimers() {
        lastAccelNs = 0L
        lastGyroNs = 0L
        lastMagNs = 0L
        lastEmitElapsedNs = 0L
    }

    fun start() {
        synchronized(lifecycleLock) {
            if (sensorThread != null) return

            clearTimers()
            resetTimersPending = false

            val thread = HandlerThread("ImuSensorThread", Process.THREAD_PRIORITY_MORE_FAVORABLE)
            thread.start()
            sensorThread = thread
            val handler = Handler(thread.looper)

            val registered = mutableListOf<String>()
            if (ImuSensorChannel.ACCEL in enabledChannels) {
                accelSensor?.let {
                    sensorManager.registerListener(this, it, samplingDelay, handler)
                    registered.add(if (it.type == Sensor.TYPE_ACCELEROMETER_UNCALIBRATED) "Accel(Uncal)" else "Accel")
                }
            }
            if (ImuSensorChannel.GYRO in enabledChannels) {
                gyroSensor?.let {
                    sensorManager.registerListener(this, it, samplingDelay, handler)
                    registered.add(if (it.type == Sensor.TYPE_GYROSCOPE_UNCALIBRATED) "Gyro(Uncal)" else "Gyro")
                }
            }
            if (ImuSensorChannel.MAG in enabledChannels) {
                magSensor?.let {
                    sensorManager.registerListener(this, it, samplingDelay, handler)
                    registered.add(if (it.type == Sensor.TYPE_MAGNETIC_FIELD_UNCALIBRATED) "Mag(Uncal)" else "Mag")
                }
            }
            if (ImuSensorChannel.ROTATION_VECTOR in enabledChannels) {
                rotSensor?.let {
                    sensorManager.registerListener(this, it, samplingDelay, handler)
                    registered.add("RotVec")
                }
            }
            CrashStore.logInfo("Sensors", "Started listeners on ImuSensorThread (delay=$samplingDelay): ${registered.joinToString(", ")}")
        }
    }

    fun stop() {
        synchronized(lifecycleLock) {
            val thread = sensorThread ?: return
            sensorManager.unregisterListener(this)
            thread.quitSafely()
            sensorThread = null
            clearTimers()
            resetTimersPending = false
            CrashStore.logInfo("Sensors", "Stopped listeners")
        }
    }

    override fun onSensorChanged(event: SensorEvent) {
        if (paused) return
        if (resetTimersPending) {
            clearTimers()
            resetTimersPending = false
        }

        val vals = event.values
        val ts = event.timestamp

        when (event.sensor.type) {
            Sensor.TYPE_ACCELEROMETER, Sensor.TYPE_ACCELEROMETER_UNCALIBRATED -> {
                val v = SensorSanitizer.finiteVec3OrNull(vals) ?: return
                if (!SensorSanitizer.isMonotonicTimestamp(lastAccelNs, ts)) return
                latestAccel = v
                receivedAccel = true
                if (recordHistory) accelBuf.add(v)
                accelHz = SensorSanitizer.smoothHz(accelHz, lastAccelNs, ts)
                lastAccelNs = ts
                onAccelSample?.invoke(ts, v)
            }
            Sensor.TYPE_GYROSCOPE, Sensor.TYPE_GYROSCOPE_UNCALIBRATED -> {
                val v = SensorSanitizer.finiteVec3OrNull(vals) ?: return
                if (!SensorSanitizer.isMonotonicTimestamp(lastGyroNs, ts)) return
                if (event.sensor.type == Sensor.TYPE_GYROSCOPE_UNCALIBRATED) {
                    SensorSanitizer.finiteVec3OrNull(vals, offset = 3)?.let { androidGyroBias = it }
                }
                latestGyro = v
                receivedGyro = true
                if (recordHistory) gyroBuf.add(v)
                gyroHz = SensorSanitizer.smoothHz(gyroHz, lastGyroNs, ts)
                lastGyroNs = ts
                onGyroSample?.invoke(ts, v)
            }
            Sensor.TYPE_MAGNETIC_FIELD, Sensor.TYPE_MAGNETIC_FIELD_UNCALIBRATED -> {
                val v = SensorSanitizer.finiteVec3OrNull(vals) ?: return
                if (!SensorSanitizer.isMonotonicTimestamp(lastMagNs, ts)) return
                if (event.sensor.type == Sensor.TYPE_MAGNETIC_FIELD_UNCALIBRATED) {
                    SensorSanitizer.finiteVec3OrNull(vals, offset = 3)?.let { androidMagBias = it }
                }
                latestMag = v
                receivedMag = true
                if (recordHistory) magBuf.add(v)
                magHz = SensorSanitizer.smoothHz(magHz, lastMagNs, ts)
                lastMagNs = ts
                onMagSample?.invoke(ts, v)
            }
            Sensor.TYPE_ROTATION_VECTOR, Sensor.TYPE_GAME_ROTATION_VECTOR -> {
                if (!SensorSanitizer.isValidRotationVector(vals)) return
                SensorManager.getRotationMatrixFromVector(rotMatrixBuf, vals)
                if (!SensorSanitizer.isFiniteMatrix9(rotMatrixBuf)) return
                latestRot = SO3(
                    Mat3(
                        rotMatrixBuf[0].toDouble(), rotMatrixBuf[1].toDouble(), rotMatrixBuf[2].toDouble(),
                        rotMatrixBuf[3].toDouble(), rotMatrixBuf[4].toDouble(), rotMatrixBuf[5].toDouble(),
                        rotMatrixBuf[6].toDouble(), rotMatrixBuf[7].toDouble(), rotMatrixBuf[8].toDouble()
                    )
                )
            }
        }

        val nowElapsedNs = SystemClock.elapsedRealtimeNanos()
        if (nowElapsedNs - lastEmitElapsedNs >= emitIntervalNs) {
            lastEmitElapsedNs = nowElapsedNs
            _snapshot.value = SensorSnapshot(
                accel = latestAccel,
                gyro = latestGyro,
                mag = latestMag,
                worldRotation = latestRot,
                accelHz = accelHz,
                gyroHz = gyroHz,
                magHz = magHz,
                accelHistory = if (recordHistory) accelBuf.snapshot() else emptyList(),
                gyroHistory = if (recordHistory) gyroBuf.snapshot() else emptyList(),
                magHistory = if (recordHistory) magBuf.snapshot() else emptyList(),
                hasAccel = hasAccel,
                hasGyro = hasGyro,
                hasMag = hasMag,
                hasRotVec = hasRotVec,
                hasReceivedAccel = receivedAccel,
                hasReceivedGyro = receivedGyro,
                hasReceivedMag = receivedMag
            )
        }
    }

    override fun onAccuracyChanged(sensor: Sensor?, accuracy: Int) {
        // Handled explicitly in calibration labs
    }

    companion object {
        private const val PLOT_WINDOW = 160
        const val DEFAULT_EMIT_INTERVAL_NS = 50_000_000L // 20 Hz UI telemetry
        const val PLOT_EMIT_INTERVAL_NS = 25_000_000L // 40 Hz for live oscilloscope plots
    }
}
