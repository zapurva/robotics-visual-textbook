package com.robotics.textbook.diagnostics

import android.app.ActivityManager
import android.content.Context
import android.hardware.Sensor
import android.hardware.SensorManager
import android.hardware.camera2.CameraCharacteristics
import android.hardware.camera2.CameraManager
import android.os.Build
import java.util.Locale

data class SensorCapability(
    val label: String,
    val present: Boolean,
    val isImuStream: Boolean = false,
    val name: String = "Not available",
    val vendor: String = "",
    val maxRateHz: Double = 0.0,
    val resolution: Float = 0f,
    val maxRange: Float = 0f
)

data class CameraCapability(
    val id: String,
    val facing: String,
    val hardwareLevel: String,
    val timestampSource: String,
    val focalLengthsMm: String
)

data class DeviceCapabilitiesReport(
    val deviceModel: String,
    val androidVersion: String,
    val apiLevel: Int,
    val glesVersion: String,
    val sensors: List<SensorCapability>,
    val cameras: List<CameraCapability>
) {
    fun toPlainText(): String = buildString {
        appendLine("Device: $deviceModel")
        appendLine("OS: Android $androidVersion (API $apiLevel)")
        appendLine("OpenGL ES: $glesVersion")
        appendLine("--- Sensors ---")
        sensors.forEach { s ->
            if (s.present) {
                appendLine("${s.label}: ${s.name} (${s.vendor}) | max ${String.format(Locale.US, "%.0f", s.maxRateHz)} Hz | range ${s.maxRange}")
            } else {
                appendLine("${s.label}: MISSING")
            }
        }
        appendLine("--- Cameras ---")
        cameras.forEach { c ->
            appendLine("Cam ${c.id} (${c.facing}): ${c.hardwareLevel} | ts=${c.timestampSource} | f=${c.focalLengthsMm}")
        }
    }
}

object DeviceCapabilitiesInspector {

    fun inspect(context: Context): DeviceCapabilitiesReport {
        val am = context.getSystemService(Context.ACTIVITY_SERVICE) as? ActivityManager
        val glesVersion = am?.deviceConfigurationInfo?.glEsVersion ?: "unknown"

        val sm = context.getSystemService(Context.SENSOR_SERVICE) as? SensorManager
        val sensorSpecs = listOf(
            Triple("Accelerometer", Sensor.TYPE_ACCELEROMETER, true),
            Triple("Accelerometer (Uncal)", Sensor.TYPE_ACCELEROMETER_UNCALIBRATED, true),
            Triple("Gyroscope", Sensor.TYPE_GYROSCOPE, true),
            Triple("Gyroscope (Uncal)", Sensor.TYPE_GYROSCOPE_UNCALIBRATED, true),
            Triple("Magnetometer", Sensor.TYPE_MAGNETIC_FIELD, true),
            Triple("Magnetometer (Uncal)", Sensor.TYPE_MAGNETIC_FIELD_UNCALIBRATED, true),
            Triple("Rotation Vector", Sensor.TYPE_ROTATION_VECTOR, false),
            Triple("Game Rotation Vector", Sensor.TYPE_GAME_ROTATION_VECTOR, false)
        )

        val sensors = sensorSpecs.map { (label, type, isImu) ->
            val sensor = sm?.getDefaultSensor(type)
            if (sensor == null) {
                SensorCapability(label = label, present = false, isImuStream = isImu)
            } else {
                val maxHz = if (sensor.minDelay > 0) 1_000_000.0 / sensor.minDelay else 0.0
                SensorCapability(
                    label = label,
                    present = true,
                    isImuStream = isImu,
                    name = sensor.name,
                    vendor = sensor.vendor,
                    maxRateHz = maxHz,
                    resolution = sensor.resolution,
                    maxRange = sensor.maximumRange
                )
            }
        }

        val cameras = mutableListOf<CameraCapability>()
        try {
            val cm = context.getSystemService(Context.CAMERA_SERVICE) as? CameraManager
            if (cm != null) {
                for (id in cm.cameraIdList) {
                    val chars = cm.getCameraCharacteristics(id)
                    val facing = when (chars.get(CameraCharacteristics.LENS_FACING)) {
                        CameraCharacteristics.LENS_FACING_BACK -> "Back"
                        CameraCharacteristics.LENS_FACING_FRONT -> "Front"
                        CameraCharacteristics.LENS_FACING_EXTERNAL -> "External"
                        else -> "Unknown"
                    }
                    val level = when (chars.get(CameraCharacteristics.INFO_SUPPORTED_HARDWARE_LEVEL)) {
                        CameraCharacteristics.INFO_SUPPORTED_HARDWARE_LEVEL_3 -> "LEVEL_3"
                        CameraCharacteristics.INFO_SUPPORTED_HARDWARE_LEVEL_FULL -> "FULL"
                        CameraCharacteristics.INFO_SUPPORTED_HARDWARE_LEVEL_LIMITED -> "LIMITED"
                        CameraCharacteristics.INFO_SUPPORTED_HARDWARE_LEVEL_LEGACY -> "LEGACY"
                        CameraCharacteristics.INFO_SUPPORTED_HARDWARE_LEVEL_EXTERNAL -> "EXTERNAL"
                        else -> "UNKNOWN"
                    }
                    val tsSource = when (chars.get(CameraCharacteristics.SENSOR_INFO_TIMESTAMP_SOURCE)) {
                        CameraCharacteristics.SENSOR_INFO_TIMESTAMP_SOURCE_REALTIME -> "REALTIME (IMU-synced)"
                        CameraCharacteristics.SENSOR_INFO_TIMESTAMP_SOURCE_UNKNOWN -> "UNKNOWN"
                        else -> "OTHER"
                    }
                    val focal = chars.get(CameraCharacteristics.LENS_INFO_AVAILABLE_FOCAL_LENGTHS)
                        ?.joinToString(", ") { "${String.format(Locale.US, "%.2f", it)}mm" } ?: "n/a"
                    cameras.add(
                        CameraCapability(
                            id = id,
                            facing = facing,
                            hardwareLevel = level,
                            timestampSource = tsSource,
                            focalLengthsMm = focal
                        )
                    )
                }
            }
        } catch (e: Exception) {
            CrashStore.logWarn("CameraInspect", "Could not inspect cameras: ${e.message}")
        }

        return DeviceCapabilitiesReport(
            deviceModel = "${Build.MANUFACTURER} ${Build.MODEL}",
            androidVersion = Build.VERSION.RELEASE,
            apiLevel = Build.VERSION.SDK_INT,
            glesVersion = glesVersion,
            sensors = sensors,
            cameras = cameras
        )
    }
}
