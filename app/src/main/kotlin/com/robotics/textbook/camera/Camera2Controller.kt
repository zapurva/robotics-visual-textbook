package com.robotics.textbook.camera

import android.annotation.SuppressLint
import android.content.Context
import android.graphics.SurfaceTexture
import android.hardware.camera2.CameraCaptureSession
import android.hardware.camera2.CameraCharacteristics
import android.hardware.camera2.CameraDevice
import android.hardware.camera2.CameraManager
import android.hardware.camera2.CaptureRequest
import android.hardware.camera2.CaptureResult
import android.hardware.camera2.TotalCaptureResult
import android.os.Handler
import android.os.HandlerThread
import android.util.Size
import android.view.Surface
import com.robotics.textbook.diagnostics.CrashStore
import com.robotics.textbook.math.CameraIntrinsics
import com.robotics.textbook.math.DistortionCoeffs
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlin.math.abs

/** Static optical & hardware capabilities queried from Android Camera2 characteristics. */
data class CameraHardwareProfile(
    val cameraId: String = "0",
    val hardwareLevel: String = "UNKNOWN",
    val sensorOrientationDeg: Int = 90,
    val pixelArrayWidth: Int = 4000,
    val pixelArrayHeight: Int = 3000,
    val sensorWidthMm: Double = 6.4,
    val sensorHeightMm: Double = 4.8,
    val focalLengthMm: Double = 5.5,
    val minFocusDiopters: Float = 0f,
    val supportsManualFocus: Boolean = false,
    val supportsOis: Boolean = false,
    val timestampSyncedToImu: Boolean = false,
    val hasFactoryIntrinsics: Boolean = false,
    val intrinsicsFullArray: CameraIntrinsics = CameraIntrinsics.fromFocalMm(5.5, 6.4, 4.8, 4000, 3000),
    val factoryDistortion: DistortionCoeffs = DistortionCoeffs.ZERO,
    val previewSize: Size = Size(1280, 960)
) {
    /**
     * Maps the full-sensor intrinsics K into a portrait display canvas of dimensions (viewW, viewH),
     * accounting for sensor mount rotation (typically 90 deg on smartphones).
     */
    fun intrinsicsForDisplay(viewW: Int, viewH: Int): CameraIntrinsics {
        if (viewW <= 0 || viewH <= 0) return intrinsicsFullArray
        val rotated = sensorOrientationDeg == 90 || sensorOrientationDeg == 270
        val srcW = if (rotated) pixelArrayHeight.toDouble() else pixelArrayWidth.toDouble()
        val srcH = if (rotated) pixelArrayWidth.toDouble() else pixelArrayHeight.toDouble()
        val srcFx = if (rotated) intrinsicsFullArray.fy else intrinsicsFullArray.fx
        val srcFy = if (rotated) intrinsicsFullArray.fx else intrinsicsFullArray.fy
        val srcCx = if (rotated) (pixelArrayHeight - intrinsicsFullArray.cy) else intrinsicsFullArray.cx
        val srcCy = if (rotated) intrinsicsFullArray.cx else intrinsicsFullArray.cy

        val scaleX = viewW / srcW.coerceAtLeast(1.0)
        val scaleY = viewH / srcH.coerceAtLeast(1.0)
        return CameraIntrinsics(
            fx = srcFx * scaleX,
            fy = srcFy * scaleY,
            cx = srcCx * scaleX,
            cy = srcCy * scaleY,
            width = viewW,
            height = viewH
        )
    }
}

/** Live per-frame metadata reported by Camera2 TotalCaptureResult. */
data class CameraTelemetry(
    val streaming: Boolean = false,
    val fps: Double = 0.0,
    val exposureMs: Double = 0.0,
    val iso: Int = 0,
    val focusDiopters: Float = 0f,
    val oisEnabled: Boolean = false,
    val manualFocusActive: Boolean = false,
    val lastTimestampNs: Long = 0L,
    val errorMessage: String? = null
)

/**
 * Reusable Camera2 controller for Track 2 labs:
 * - Queries physical sensor size, focal length, factory K & distortion, and CLOCK_BOOTTIME sync
 * - Streams live preview into a SurfaceTexture
 * - Exposes robotics-essential manual controls (AF lock / focus distance in diopters, OIS ON/OFF)
 */
class Camera2Controller(context: Context) {

    private val cameraManager = context.getSystemService(Context.CAMERA_SERVICE) as CameraManager

    val profile: CameraHardwareProfile = inspectPrimaryBackCamera()

    private val _telemetry = MutableStateFlow(CameraTelemetry())
    val telemetry: StateFlow<CameraTelemetry> = _telemetry.asStateFlow()

    private var bgThread: HandlerThread? = null
    private var bgHandler: Handler? = null
    private var cameraDevice: CameraDevice? = null
    private var captureSession: CameraCaptureSession? = null
    private var previewSurface: Surface? = null

    @Volatile private var manualFocusEnabled = false
    @Volatile private var focusDiopters = 0.0f
    @Volatile private var oisEnabled = false

    private var lastFrameNs = 0L
    private var lastEmitNs = 0L
    private var smoothedFps = 0.0

    private fun inspectPrimaryBackCamera(): CameraHardwareProfile {
        return try {
            val backId = cameraManager.cameraIdList.firstOrNull { id ->
                cameraManager.getCameraCharacteristics(id)
                    .get(CameraCharacteristics.LENS_FACING) == CameraCharacteristics.LENS_FACING_BACK
            } ?: cameraManager.cameraIdList.firstOrNull() ?: return CameraHardwareProfile()

            val chars = cameraManager.getCameraCharacteristics(backId)
            val level = when (chars.get(CameraCharacteristics.INFO_SUPPORTED_HARDWARE_LEVEL)) {
                CameraCharacteristics.INFO_SUPPORTED_HARDWARE_LEVEL_3 -> "LEVEL_3"
                CameraCharacteristics.INFO_SUPPORTED_HARDWARE_LEVEL_FULL -> "FULL"
                CameraCharacteristics.INFO_SUPPORTED_HARDWARE_LEVEL_LIMITED -> "LIMITED"
                CameraCharacteristics.INFO_SUPPORTED_HARDWARE_LEVEL_LEGACY -> "LEGACY"
                else -> "OTHER"
            }
            val orient = chars.get(CameraCharacteristics.SENSOR_ORIENTATION) ?: 90
            val activeRect = chars.get(CameraCharacteristics.SENSOR_INFO_ACTIVE_ARRAY_SIZE)
            val arrSize = chars.get(CameraCharacteristics.SENSOR_INFO_PIXEL_ARRAY_SIZE)
            val wPx = activeRect?.width() ?: arrSize?.width ?: 4000
            val hPx = activeRect?.height() ?: arrSize?.height ?: 3000

            val phys = chars.get(CameraCharacteristics.SENSOR_INFO_PHYSICAL_SIZE)
            val wMm = phys?.width?.toDouble() ?: 6.4
            val hMm = phys?.height?.toDouble() ?: 4.8

            val focalMm = chars.get(CameraCharacteristics.LENS_INFO_AVAILABLE_FOCAL_LENGTHS)
                ?.firstOrNull()?.toDouble() ?: 5.5

            val minFocus = chars.get(CameraCharacteristics.LENS_INFO_MINIMUM_FOCUS_DISTANCE) ?: 0f
            val oisModes = chars.get(CameraCharacteristics.LENS_INFO_AVAILABLE_OPTICAL_STABILIZATION)
            val hasOis = oisModes?.contains(CaptureRequest.LENS_OPTICAL_STABILIZATION_MODE_ON) == true
            val tsSynced = chars.get(CameraCharacteristics.SENSOR_INFO_TIMESTAMP_SOURCE) ==
                CameraCharacteristics.SENSOR_INFO_TIMESTAMP_SOURCE_REALTIME

            val calArr = chars.get(CameraCharacteristics.LENS_INTRINSIC_CALIBRATION)
            val hasFactoryK = calArr != null && calArr.size >= 4 && calArr[0] > 10f && calArr[1] > 10f
            val intrinsics = if (hasFactoryK) {
                val cal = calArr!!
                CameraIntrinsics(
                    fx = cal[0].toDouble(),
                    fy = cal[1].toDouble(),
                    cx = cal[2].toDouble(),
                    cy = cal[3].toDouble(),
                    width = wPx,
                    height = hPx
                )
            } else {
                CameraIntrinsics.fromFocalMm(focalMm, wMm, hMm, wPx, hPx)
            }

            val distArr = chars.get(CameraCharacteristics.LENS_DISTORTION)
            val dist = if (distArr != null && distArr.size >= 5) {
                DistortionCoeffs(
                    k1 = distArr[0].toDouble(),
                    k2 = distArr[1].toDouble(),
                    k3 = distArr[2].toDouble(),
                    p1 = distArr[3].toDouble(),
                    p2 = distArr[4].toDouble()
                )
            } else {
                DistortionCoeffs.ZERO
            }

            // Pick a clean 4:3 preview size around 1280x960 for smooth real-time display
            val map = chars.get(CameraCharacteristics.SCALER_STREAM_CONFIGURATION_MAP)
            val sizes = map?.getOutputSizes(SurfaceTexture::class.java)?.toList().orEmpty()
            val chosen = sizes
                .filter { it.width in 640..1600 && abs(it.width.toDouble() / it.height - 4.0 / 3.0) < 0.08 }
                .minByOrNull { abs(it.width - 1280) }
                ?: sizes.minByOrNull { abs(it.width - 1280) }
                ?: Size(1280, 960)

            CameraHardwareProfile(
                cameraId = backId,
                hardwareLevel = level,
                sensorOrientationDeg = orient,
                pixelArrayWidth = wPx,
                pixelArrayHeight = hPx,
                sensorWidthMm = wMm,
                sensorHeightMm = hMm,
                focalLengthMm = focalMm,
                minFocusDiopters = minFocus,
                supportsManualFocus = minFocus > 0f,
                supportsOis = hasOis,
                timestampSyncedToImu = tsSynced,
                hasFactoryIntrinsics = hasFactoryK,
                intrinsicsFullArray = intrinsics,
                factoryDistortion = dist,
                previewSize = chosen
            )
        } catch (e: Exception) {
            CrashStore.logError("Camera2", "Failed to inspect back camera: ${e.message}")
            CameraHardwareProfile()
        }
    }

    @SuppressLint("MissingPermission")
    fun start(surfaceTexture: SurfaceTexture) {
        stop()
        try {
            val thread = HandlerThread("Camera2LabThread").also { it.start() }
            bgThread = thread
            val handler = Handler(thread.looper)
            bgHandler = handler

            surfaceTexture.setDefaultBufferSize(profile.previewSize.width, profile.previewSize.height)
            previewSurface = Surface(surfaceTexture)

            cameraManager.openCamera(
                profile.cameraId,
                object : CameraDevice.StateCallback() {
                    override fun onOpened(device: CameraDevice) {
                        cameraDevice = device
                        createSession(device, handler)
                    }

                    override fun onDisconnected(device: CameraDevice) {
                        device.close()
                        cameraDevice = null
                        _telemetry.value = _telemetry.value.copy(streaming = false)
                    }

                    override fun onError(device: CameraDevice, error: Int) {
                        device.close()
                        cameraDevice = null
                        val msg = "Camera2 open error code $error"
                        CrashStore.logError("Camera2", msg)
                        _telemetry.value = _telemetry.value.copy(streaming = false, errorMessage = msg)
                    }
                },
                handler
            )
        } catch (e: Exception) {
            CrashStore.logError("Camera2", "start() exception: ${e.message}")
            _telemetry.value = _telemetry.value.copy(streaming = false, errorMessage = e.message)
        }
    }

    private fun createSession(device: CameraDevice, handler: Handler) {
        val surface = previewSurface ?: return
        try {
            @Suppress("DEPRECATION")
            device.createCaptureSession(
                listOf(surface),
                object : CameraCaptureSession.StateCallback() {
                    override fun onConfigured(session: CameraCaptureSession) {
                        captureSession = session
                        applyRepeatingRequest()
                        CrashStore.logInfo("Camera2", "Preview session active (cam=${profile.cameraId}, ${profile.previewSize.width}x${profile.previewSize.height})")
                    }

                    override fun onConfigureFailed(session: CameraCaptureSession) {
                        val msg = "Camera2 session configuration failed"
                        CrashStore.logError("Camera2", msg)
                        _telemetry.value = _telemetry.value.copy(streaming = false, errorMessage = msg)
                    }
                },
                handler
            )
        } catch (e: Exception) {
            CrashStore.logError("Camera2", "createSession exception: ${e.message}")
            _telemetry.value = _telemetry.value.copy(streaming = false, errorMessage = e.message)
        }
    }

    fun updateControls(manualFocus: Boolean, diopters: Float, enableOis: Boolean) {
        manualFocusEnabled = manualFocus && profile.supportsManualFocus
        focusDiopters = diopters.coerceIn(0f, profile.minFocusDiopters.coerceAtLeast(0f))
        oisEnabled = enableOis && profile.supportsOis
        applyRepeatingRequest()
    }

    private fun applyRepeatingRequest() {
        val device = cameraDevice ?: return
        val session = captureSession ?: return
        val surface = previewSurface ?: return
        val handler = bgHandler ?: return

        try {
            val req = device.createCaptureRequest(CameraDevice.TEMPLATE_PREVIEW).apply {
                addTarget(surface)
                if (manualFocusEnabled) {
                    set(CaptureRequest.CONTROL_AF_MODE, CaptureRequest.CONTROL_AF_MODE_OFF)
                    set(CaptureRequest.LENS_FOCUS_DISTANCE, focusDiopters)
                } else {
                    set(CaptureRequest.CONTROL_AF_MODE, CaptureRequest.CONTROL_AF_MODE_CONTINUOUS_VIDEO)
                }
                if (profile.supportsOis) {
                    set(
                        CaptureRequest.LENS_OPTICAL_STABILIZATION_MODE,
                        if (oisEnabled) CaptureRequest.LENS_OPTICAL_STABILIZATION_MODE_ON
                        else CaptureRequest.LENS_OPTICAL_STABILIZATION_MODE_OFF
                    )
                }
                set(CaptureRequest.CONTROL_VIDEO_STABILIZATION_MODE, CaptureRequest.CONTROL_VIDEO_STABILIZATION_MODE_OFF)
            }

            session.setRepeatingRequest(
                req.build(),
                object : CameraCaptureSession.CaptureCallback() {
                    override fun onCaptureCompleted(
                        session: CameraCaptureSession,
                        request: CaptureRequest,
                        result: TotalCaptureResult
                    ) {
                        val ts = result.get(CaptureResult.SENSOR_TIMESTAMP) ?: System.nanoTime()
                        if (lastFrameNs > 0L && ts > lastFrameNs) {
                            val instFps = (1e9 / (ts - lastFrameNs)).coerceIn(1.0, 120.0)
                            smoothedFps = if (smoothedFps == 0.0) instFps else 0.9 * smoothedFps + 0.1 * instFps
                        }
                        lastFrameNs = ts

                        if (ts - lastEmitNs >= 65_000_000L) {
                            lastEmitNs = ts
                            val expNs = result.get(CaptureResult.SENSOR_EXPOSURE_TIME) ?: 0L
                            val iso = result.get(CaptureResult.SENSOR_SENSITIVITY) ?: 0
                            val focus = result.get(CaptureResult.LENS_FOCUS_DISTANCE) ?: 0f
                            val ois = result.get(CaptureResult.LENS_OPTICAL_STABILIZATION_MODE) ==
                                CaptureResult.LENS_OPTICAL_STABILIZATION_MODE_ON
                            _telemetry.value = CameraTelemetry(
                                streaming = true,
                                fps = smoothedFps,
                                exposureMs = expNs * 1e-6,
                                iso = iso,
                                focusDiopters = focus,
                                oisEnabled = ois,
                                manualFocusActive = manualFocusEnabled,
                                lastTimestampNs = ts,
                                errorMessage = null
                            )
                        }
                    }
                },
                handler
            )
        } catch (e: Exception) {
            CrashStore.logWarn("Camera2", "applyRepeatingRequest failed: ${e.message}")
        }
    }

    fun stop() {
        try {
            captureSession?.close()
        } catch (_: Exception) {
        }
        captureSession = null
        try {
            cameraDevice?.close()
        } catch (_: Exception) {
        }
        cameraDevice = null
        previewSurface?.release()
        previewSurface = null
        bgThread?.quitSafely()
        bgThread = null
        bgHandler = null
        lastFrameNs = 0L
        smoothedFps = 0.0
        _telemetry.value = _telemetry.value.copy(streaming = false)
    }
}
