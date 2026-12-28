package com.robotics.textbook.camera

import android.Manifest
import android.annotation.SuppressLint
import android.content.Context
import android.content.pm.PackageManager
import android.graphics.ImageFormat
import android.graphics.Matrix
import android.graphics.SurfaceTexture
import android.hardware.camera2.CameraCaptureSession
import android.hardware.camera2.CameraCharacteristics
import android.hardware.camera2.CameraDevice
import android.hardware.camera2.CameraManager
import android.hardware.camera2.CaptureRequest
import android.hardware.camera2.CaptureResult
import android.hardware.camera2.TotalCaptureResult
import android.hardware.camera2.params.OutputConfiguration
import android.hardware.camera2.params.SessionConfiguration
import android.media.Image
import android.media.ImageReader
import android.os.Handler
import android.os.HandlerThread
import android.os.SystemClock
import android.util.Size
import android.view.Surface
import androidx.core.content.ContextCompat
import com.robotics.textbook.diagnostics.CrashStore
import com.robotics.textbook.math.CameraIntrinsics
import com.robotics.textbook.math.DistortionCoeffs
import com.robotics.textbook.math.GrayImage
import com.robotics.textbook.math.Mat3
import com.robotics.textbook.math.SO3
import com.robotics.textbook.math.Vec3
import kotlinx.coroutines.CompletableDeferred
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.withContext
import kotlinx.coroutines.withTimeoutOrNull
import java.util.concurrent.Executor
import java.util.concurrent.Semaphore
import java.util.concurrent.TimeUnit
import java.util.concurrent.atomic.AtomicBoolean
import java.util.concurrent.atomic.AtomicReference
import kotlin.math.PI
import kotlin.math.abs

/** Converts Android [Surface] rotation constants (`ROTATION_0..270`) into degrees CCW (`0, 90, 180, 270`). */
fun displayRotationToDegrees(surfaceRotation: Int): Int = when (surfaceRotation) {
    Surface.ROTATION_90 -> 90
    Surface.ROTATION_180 -> 180
    Surface.ROTATION_270 -> 270
    else -> 0
}

/** Static optical & hardware capabilities queried from Android Camera2 characteristics. */
data class CameraHardwareProfile(
    val cameraId: String = "0",
    val hardwareLevel: String = "UNKNOWN",
    val sensorOrientationDeg: Int = 90,
    val isFrontFacing: Boolean = false,
    val pixelArrayWidth: Int = 4000,
    val pixelArrayHeight: Int = 3000,
    val sensorWidthMm: Double = 6.4,
    val sensorHeightMm: Double = 4.8,
    val focalLengthMm: Double = 5.5,
    val minFocusDiopters: Float = 0f,
    val supportsManualFocus: Boolean = false,
    val supportsOis: Boolean = false,
    val supportsDistortionCorrectionOff: Boolean = false,
    val timestampSyncedToImu: Boolean = false,
    val hasFactoryIntrinsics: Boolean = false,
    val intrinsicsFullArray: CameraIntrinsics = CameraIntrinsics.fromFocalMm(5.5, 6.4, 4.8, 4000, 3000),
    val factoryDistortion: DistortionCoeffs = DistortionCoeffs.ZERO,
    val previewSize: Size = Size(1280, 960),
    val yuvSize: Size = Size(640, 480)
) {
    /**
     * Effective clockwise rotation (0, 90, 180, 270 deg) from raw sensor coordinates into the
     * current upright display orientation given [displayRotationDeg] (0, 90, 180, 270 deg CCW).
     */
    fun effectiveDisplayOrientationDeg(displayRotationDeg: Int = 0): Int {
        val raw = if (isFrontFacing) {
            sensorOrientationDeg + displayRotationDeg
        } else {
            sensorOrientationDeg - displayRotationDeg
        }
        return ((raw % 360) + 360) % 360
    }

    /**
     * Maps the full-sensor intrinsics K into a display canvas of dimensions (viewW, viewH),
     * handling all 4 [sensorOrientationDeg] mount angles and all 4 [displayRotationDeg] screen
     * rotations (for portrait phones as well as tablets/unfolded foldables) with uniform
     * center-crop scaling matching [centerCropTransformMatrix].
     */
    fun intrinsicsForDisplay(viewW: Int, viewH: Int, displayRotationDeg: Int = 0): CameraIntrinsics {
        if (viewW <= 0 || viewH <= 0) return intrinsicsFullArray
        val wArr = pixelArrayWidth.toDouble().coerceAtLeast(1.0)
        val hArr = pixelArrayHeight.toDouble().coerceAtLeast(1.0)
        val orient = effectiveDisplayOrientationDeg(displayRotationDeg)

        val srcW: Double
        val srcH: Double
        val srcFx: Double
        val srcFy: Double
        val srcCx: Double
        val srcCy: Double
        when (orient) {
            90 -> {
                srcW = hArr; srcH = wArr
                srcFx = intrinsicsFullArray.fy; srcFy = intrinsicsFullArray.fx
                srcCx = hArr - intrinsicsFullArray.cy; srcCy = intrinsicsFullArray.cx
            }
            180 -> {
                srcW = wArr; srcH = hArr
                srcFx = intrinsicsFullArray.fx; srcFy = intrinsicsFullArray.fy
                srcCx = wArr - intrinsicsFullArray.cx; srcCy = hArr - intrinsicsFullArray.cy
            }
            270 -> {
                srcW = hArr; srcH = wArr
                srcFx = intrinsicsFullArray.fy; srcFy = intrinsicsFullArray.fx
                srcCx = intrinsicsFullArray.cy; srcCy = wArr - intrinsicsFullArray.cx
            }
            else -> {
                srcW = wArr; srcH = hArr
                srcFx = intrinsicsFullArray.fx; srcFy = intrinsicsFullArray.fy
                srcCx = intrinsicsFullArray.cx; srcCy = intrinsicsFullArray.cy
            }
        }

        // Uniform center-crop scaling preserves square pixels (no anamorphic stretch on 16:9 fallbacks)
        val scale = maxOf(viewW / srcW, viewH / srcH)
        val offX = (viewW - srcW * scale) * 0.5
        val offY = (viewH - srcH * scale) * 0.5
        return CameraIntrinsics(
            fx = srcFx * scale,
            fy = srcFy * scale,
            cx = srcCx * scale + offX,
            cy = srcCy * scale + offY,
            width = viewW,
            height = viewH
        )
    }

    /**
     * Computes a [TextureView] transform matrix that cancels anamorphic stretching, compensates
     * for [displayRotationDeg] (0, 90, 180, 270 deg CCW on tablets/foldables), and applies
     * uniform center-crop matching [intrinsicsForDisplay].
     */
    fun centerCropTransformMatrix(viewW: Int, viewH: Int, displayRotationDeg: Int = 0): Matrix {
        val matrix = Matrix()
        if (viewW <= 0 || viewH <= 0) return matrix
        val sensorOrient = ((sensorOrientationDeg % 360) + 360) % 360
        val dispRot = ((displayRotationDeg % 360) + 360) % 360
        // SurfaceFlinger delivers the texture upright for natural orientation (ROTATION_0)
        val naturalRotated = sensorOrient == 90 || sensorOrient == 270
        val natW = (if (naturalRotated) previewSize.height else previewSize.width).toFloat().coerceAtLeast(1f)
        val natH = (if (naturalRotated) previewSize.width else previewSize.height).toFloat().coerceAtLeast(1f)

        val dispRotated = dispRot == 90 || dispRot == 270
        val dispW = if (dispRotated) natH else natW
        val dispH = if (dispRotated) natW else natH
        val scale = maxOf(viewW / dispW, viewH / dispH)
        val cx = viewW * 0.5f
        val cy = viewH * 0.5f

        if (dispRot == 0) {
            matrix.setScale((natW * scale) / viewW, (natH * scale) / viewH, cx, cy)
        } else {
            // Undo TextureView stretch to native aspect -> counter-rotate display -> uniform center-crop
            matrix.setScale(natW / viewW, natH / viewH, cx, cy)
            matrix.postRotate(-dispRot.toFloat(), cx, cy)
            matrix.postScale(scale, scale, cx, cy)
        }
        return matrix
    }

    /**
     * Rotates Brown-Conrady tangential distortion (p1, p2) from landscape sensor coordinates into
     * display coordinates for all 4 [sensorOrientationDeg] mount angles and [displayRotationDeg].
     * Radial coefficients (k1, k2, k3) are rotation-invariant.
     */
    fun distortionForDisplay(displayRotationDeg: Int = 0): DistortionCoeffs {
        val d = factoryDistortion
        val orient = effectiveDisplayOrientationDeg(displayRotationDeg)
        val (p1Rot, p2Rot) = when (orient) {
            90 -> d.p2 to -d.p1
            180 -> -d.p1 to -d.p2
            270 -> -d.p2 to d.p1
            else -> d.p1 to d.p2
        }
        return DistortionCoeffs(k1 = d.k1, k2 = d.k2, k3 = d.k3, p1 = p1Rot, p2 = p2Rot)
    }

    /**
     * Nominal rotation R_{C_disp, B} mapping Android IMU body vectors (fixed to natural orientation)
     * into the upright camera display frame (+X right, +Y down, +Z optical axis out of lens),
     * accounting for [displayRotationDeg] (0, 90, 180, 270 deg CCW).
     */
    fun displayCameraFromImuRotation(displayRotationDeg: Int = 0): SO3 {
        val basePortrait = if (isFrontFacing) {
            // Front camera looks along +Z_B; unmirrored optical frame has +X_C = -X_B, +Y_C = -Y_B, +Z_C = +Z_B
            SO3(
                Mat3(
                    -1.0, 0.0, 0.0,
                    0.0, -1.0, 0.0,
                    0.0, 0.0, 1.0
                )
            )
        } else {
            // Back camera looks along -Z_B; upright portrait has +X_C = +X_B, +Y_C = -Y_B, +Z_C = -Z_B
            SO3(
                Mat3(
                    1.0, 0.0, 0.0,
                    0.0, -1.0, 0.0,
                    0.0, 0.0, -1.0
                )
            )
        }
        val dispRot = ((displayRotationDeg % 360) + 360) % 360
        if (dispRot == 0) return basePortrait
        val rotZ = (if (isFrontFacing) dispRot else -dispRot) * PI / 180.0
        return (SO3.exp(Vec3(0.0, 0.0, rotZ)) * basePortrait).reorthogonalize()
    }

    /**
     * Nominal rotation R_{C_raw, B} mapping Android IMU body vectors into the raw physical camera
     * sensor frame accounting for [sensorOrientationDeg] (0, 90, 180, 270) and lens facing.
     */
    fun rawSensorFromImuRotation(): SO3 {
        val orientRad = -(((sensorOrientationDeg % 360) + 360) % 360) * PI / 180.0
        return (SO3.exp(Vec3(0.0, 0.0, orientRad)) * displayCameraFromImuRotation(0)).reorthogonalize()
    }
}

/** One hardware-timestamped grayscale frame captured from Camera2 YUV_420_888 ImageReader. */
data class TimestampedGrayFrame(
    val gray: GrayImage,
    val sensorTimestampNs: Long,
    val systemElapsedNs: Long
)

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
 * - Lazily queries & caches physical sensor size, focal length, factory K & distortion, and CLOCK_BOOTTIME sync off the Main Thread
 * - Streams live preview into a SurfaceTexture (plus optional YUV_420_888 ImageReader with hardware SENSOR_TIMESTAMP)
 * - Exposes robotics-essential manual controls (AF lock / focus distance in diopters, OIS ON/OFF) posted on Camera2LabThread
 */
class Camera2Controller(context: Context) {

    private val appContext = context.applicationContext
    private val cameraManager = appContext.getSystemService(Context.CAMERA_SERVICE) as CameraManager

    private val _profileState = MutableStateFlow(cachedProfile ?: CameraHardwareProfile())
    val profileState: StateFlow<CameraHardwareProfile> = _profileState.asStateFlow()
    val profile: CameraHardwareProfile get() = _profileState.value

    private val _telemetry = MutableStateFlow(CameraTelemetry())
    val telemetry: StateFlow<CameraTelemetry> = _telemetry.asStateFlow()

    private val lifecycleLock = Any()
    private val openCloseLock = Semaphore(1)

    @Volatile private var sessionGeneration: Long = 0L
    private var activeOpenSettler: (() -> Unit)? = null
    private var bgThread: HandlerThread? = null
    private var bgHandler: Handler? = null
    private var cameraDevice: CameraDevice? = null
    private var captureSession: CameraCaptureSession? = null
    private var previewSurface: Surface? = null
    private var yuvImageReader: ImageReader? = null

    private data class PendingYuvRequest(
        val targetW: Int,
        val targetH: Int,
        val displayRotationDeg: Int,
        val deferred: CompletableDeferred<TimestampedGrayFrame?>
    )
    private val pendingYuvRequest = AtomicReference<PendingYuvRequest?>(null)

    @Volatile private var manualFocusEnabled = false
    @Volatile private var focusDiopters = 0.0f
    @Volatile private var oisEnabled = false

    @Volatile private var lastFrameNs = 0L
    @Volatile private var lastEmitNs = 0L
    @Volatile private var smoothedFps = 0.0

    /**
     * Loads and caches [CameraHardwareProfile] off the Main Thread so entering chapters on the
     * Read tab never blocks the UI thread with Camera2 Binder IPC.
     */
    suspend fun ensureProfileLoaded(): CameraHardwareProfile {
        cachedProfile?.let { existing ->
            if (_profileState.value != existing) _profileState.value = existing
            return existing
        }
        return withContext(Dispatchers.IO) {
            loadProfileSync()
        }
    }

    private fun loadProfileSync(): CameraHardwareProfile {
        cachedProfile?.let { existing ->
            _profileState.value = existing
            return existing
        }
        val inspected = inspectPrimaryBackCamera()
        cachedProfile = inspected
        _profileState.value = inspected
        return inspected
    }

    private fun inspectPrimaryBackCamera(): CameraHardwareProfile {
        return try {
            val idList = cameraManager.cameraIdList
            val backId = idList.firstOrNull { id ->
                cameraManager.getCameraCharacteristics(id)
                    .get(CameraCharacteristics.LENS_FACING) == CameraCharacteristics.LENS_FACING_BACK
            } ?: idList.firstOrNull() ?: return CameraHardwareProfile()

            val chars = cameraManager.getCameraCharacteristics(backId)
            val isFront = chars.get(CameraCharacteristics.LENS_FACING) == CameraCharacteristics.LENS_FACING_FRONT
            val level = when (chars.get(CameraCharacteristics.INFO_SUPPORTED_HARDWARE_LEVEL)) {
                CameraCharacteristics.INFO_SUPPORTED_HARDWARE_LEVEL_3 -> "LEVEL_3"
                CameraCharacteristics.INFO_SUPPORTED_HARDWARE_LEVEL_FULL -> "FULL"
                CameraCharacteristics.INFO_SUPPORTED_HARDWARE_LEVEL_LIMITED -> "LIMITED"
                CameraCharacteristics.INFO_SUPPORTED_HARDWARE_LEVEL_LEGACY -> "LEGACY"
                else -> "OTHER"
            }
            val rawOrient = chars.get(CameraCharacteristics.SENSOR_ORIENTATION) ?: 90
            val orient = when (((rawOrient % 360) + 360) % 360) {
                0, 90, 180, 270 -> ((rawOrient % 360) + 360) % 360
                else -> 90
            }

            val preCorrRect = chars.get(CameraCharacteristics.SENSOR_INFO_PRE_CORRECTION_ACTIVE_ARRAY_SIZE)
            val activeRect = chars.get(CameraCharacteristics.SENSOR_INFO_ACTIVE_ARRAY_SIZE)
            val arrSize = chars.get(CameraCharacteristics.SENSOR_INFO_PIXEL_ARRAY_SIZE)

            val calArr = chars.get(CameraCharacteristics.LENS_INTRINSIC_CALIBRATION)
            val hasFactoryK = calArr != null && calArr.size >= 4 &&
                calArr[0].isFinite() && calArr[1].isFinite() && calArr[2].isFinite() && calArr[3].isFinite() &&
                calArr[0] > 10f && calArr[1] > 10f

            // LENS_INTRINSIC_CALIBRATION is specified in SENSOR_INFO_PRE_CORRECTION_ACTIVE_ARRAY_SIZE coordinates
            val wPx = (if (hasFactoryK) preCorrRect?.width() else null)?.takeIf { it > 0 }
                ?: activeRect?.width()?.takeIf { it > 0 }
                ?: arrSize?.width?.takeIf { it > 0 }
                ?: 4000
            val hPx = (if (hasFactoryK) preCorrRect?.height() else null)?.takeIf { it > 0 }
                ?: activeRect?.height()?.takeIf { it > 0 }
                ?: arrSize?.height?.takeIf { it > 0 }
                ?: 3000

            val phys = chars.get(CameraCharacteristics.SENSOR_INFO_PHYSICAL_SIZE)
            val wMm = phys?.width?.toDouble()?.takeIf { it.isFinite() && it > 0.1 } ?: 6.4
            val hMm = phys?.height?.toDouble()?.takeIf { it.isFinite() && it > 0.1 } ?: 4.8

            val focalMm = chars.get(CameraCharacteristics.LENS_INFO_AVAILABLE_FOCAL_LENGTHS)
                ?.firstOrNull { it.isFinite() && it > 0.1f }?.toDouble() ?: 5.5

            val minFocus = (chars.get(CameraCharacteristics.LENS_INFO_MINIMUM_FOCUS_DISTANCE) ?: 0f)
                .takeIf { it.isFinite() && it >= 0f } ?: 0f
            val afModes = chars.get(CameraCharacteristics.CONTROL_AF_AVAILABLE_MODES)
            val hasAfOff = afModes?.contains(CaptureRequest.CONTROL_AF_MODE_OFF) == true
            val supportsManualFocus = minFocus > 0f && hasAfOff

            val oisModes = chars.get(CameraCharacteristics.LENS_INFO_AVAILABLE_OPTICAL_STABILIZATION)
            val hasOis = oisModes?.contains(CaptureRequest.LENS_OPTICAL_STABILIZATION_MODE_ON) == true
            val tsSynced = chars.get(CameraCharacteristics.SENSOR_INFO_TIMESTAMP_SOURCE) ==
                CameraCharacteristics.SENSOR_INFO_TIMESTAMP_SOURCE_REALTIME

            var supportsDistOff = false
            var ispAlwaysUndistorts = false
            val distModes = chars.get(CameraCharacteristics.DISTORTION_CORRECTION_AVAILABLE_MODES)
            if (distModes != null) {
                supportsDistOff = distModes.contains(CaptureRequest.DISTORTION_CORRECTION_MODE_OFF)
                val hasOn = distModes.contains(CaptureRequest.DISTORTION_CORRECTION_MODE_FAST) ||
                    distModes.contains(CaptureRequest.DISTORTION_CORRECTION_MODE_HIGH_QUALITY)
                ispAlwaysUndistorts = !supportsDistOff && hasOn
            }

            val intrinsics = if (hasFactoryK) {
                val cal = calArr!!
                CameraIntrinsics(
                    fx = cal[0].toDouble(),
                    fy = cal[1].toDouble(),
                    cx = cal[2].toDouble().coerceIn(0.0, wPx.toDouble()),
                    cy = cal[3].toDouble().coerceIn(0.0, hPx.toDouble()),
                    width = wPx,
                    height = hPx
                )
            } else {
                CameraIntrinsics.fromFocalMm(focalMm, wMm, hMm, wPx, hPx)
            }

            val distArr = chars.get(CameraCharacteristics.LENS_DISTORTION)
            val dist = if (!ispAlwaysUndistorts && distArr != null && distArr.size >= 5 &&
                (0 until 5).all { distArr[it].isFinite() }
            ) {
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
                .filter { it.width in 640..1600 && it.height > 0 && abs(it.width.toDouble() / it.height - 4.0 / 3.0) < 0.08 }
                .minByOrNull { abs(it.width - 1280) }
                ?: sizes.filter { it.width > 0 && it.height > 0 }.minByOrNull { abs(it.width - 1280) }
                ?: Size(1280, 960)

            val yuvSizes = map?.getOutputSizes(ImageFormat.YUV_420_888)?.toList().orEmpty()
            val previewAspect = chosen.width.toDouble() / chosen.height.coerceAtLeast(1)
            val chosenYuv = yuvSizes
                .filter { it.width in 320..800 && it.height > 0 && abs(it.width.toDouble() / it.height - previewAspect) < 0.1 }
                .minByOrNull { abs(it.width - 640) }
                ?: yuvSizes.filter { it.width in 320..800 && it.height > 0 }.minByOrNull { abs(it.width - 640) }
                ?: Size(640, 480)

            CameraHardwareProfile(
                cameraId = backId,
                hardwareLevel = level,
                sensorOrientationDeg = orient,
                isFrontFacing = isFront,
                pixelArrayWidth = wPx,
                pixelArrayHeight = hPx,
                sensorWidthMm = wMm,
                sensorHeightMm = hMm,
                focalLengthMm = focalMm,
                minFocusDiopters = minFocus,
                supportsManualFocus = supportsManualFocus,
                supportsOis = hasOis,
                supportsDistortionCorrectionOff = supportsDistOff,
                timestampSyncedToImu = tsSynced,
                hasFactoryIntrinsics = hasFactoryK,
                intrinsicsFullArray = intrinsics,
                factoryDistortion = dist,
                previewSize = chosen,
                yuvSize = chosenYuv
            )
        } catch (e: Exception) {
            CrashStore.logError("Camera2", "Failed to inspect back camera: ${e.message}")
            CameraHardwareProfile()
        }
    }

    /**
     * Captures the next hardware-timestamped grayscale frame from the active YUV_420_888
     * [ImageReader] (started via `start(surfaceTexture, enableYuvFrames = true)`), rotated and
     * center-cropped into `(targetW, targetH)` matching [CameraHardwareProfile.intrinsicsForDisplay].
     */
    suspend fun captureTimestampedGrayFrame(
        targetW: Int,
        targetH: Int,
        timeoutMs: Long = 1000L,
        displayRotationDeg: Int = 0
    ): TimestampedGrayFrame? {
        if (synchronized(lifecycleLock) { yuvImageReader == null }) return null
        val deferred = CompletableDeferred<TimestampedGrayFrame?>()
        val req = PendingYuvRequest(targetW, targetH, displayRotationDeg, deferred)
        pendingYuvRequest.getAndSet(req)?.deferred?.complete(null)
        return withTimeoutOrNull(timeoutMs) {
            deferred.await()
        }.also {
            pendingYuvRequest.compareAndSet(req, null)
        }
    }

    @SuppressLint("MissingPermission")
    fun start(surfaceTexture: SurfaceTexture, enableYuvFrames: Boolean = false) {
        stop()

        if (ContextCompat.checkSelfPermission(appContext, Manifest.permission.CAMERA) !=
            PackageManager.PERMISSION_GRANTED
        ) {
            _telemetry.value = _telemetry.value.copy(
                streaming = false,
                errorMessage = "Camera permission not granted"
            )
            return
        }

        val acquired = try {
            openCloseLock.tryAcquire(1500, TimeUnit.MILLISECONDS)
        } catch (_: InterruptedException) {
            Thread.currentThread().interrupt()
            false
        }
        if (!acquired) {
            val msg = "Timed out waiting for previous Camera2 close"
            CrashStore.logError("Camera2", msg)
            _telemetry.value = _telemetry.value.copy(streaming = false, errorMessage = msg)
            return
        }

        val openSettled = AtomicBoolean(false)
        val settleOpen: () -> Unit = {
            if (openSettled.compareAndSet(false, true)) {
                openCloseLock.release()
            }
        }

        var localThread: HandlerThread? = null
        var localSurface: Surface? = null
        var localReader: ImageReader? = null
        var startedGen = 0L

        try {
            val thread = HandlerThread("Camera2LabThread").also { it.start() }
            localThread = thread
            val handler = Handler(thread.looper)

            // Ensure profile is populated (uses cache if already loaded off Main Thread)
            val activeProfile = cachedProfile ?: loadProfileSync()

            surfaceTexture.setDefaultBufferSize(activeProfile.previewSize.width, activeProfile.previewSize.height)
            val surface = Surface(surfaceTexture)
            localSurface = surface

            val reader = if (enableYuvFrames) {
                ImageReader.newInstance(
                    activeProfile.yuvSize.width,
                    activeProfile.yuvSize.height,
                    ImageFormat.YUV_420_888,
                    2
                ).also { ir ->
                    ir.setOnImageAvailableListener({ r ->
                        val img = try {
                            r.acquireLatestImage()
                        } catch (_: Exception) {
                            null
                        } ?: return@setOnImageAvailableListener
                        img.use { image ->
                            val req = pendingYuvRequest.getAndSet(null) ?: return@use
                            val sysNs = SystemClock.elapsedRealtimeNanos()
                            val gray = yuvImageToPortraitGray(
                                image = image,
                                sensorOrientationDeg = activeProfile.effectiveDisplayOrientationDeg(req.displayRotationDeg),
                                targetW = req.targetW,
                                targetH = req.targetH
                            )
                            req.deferred.complete(
                                TimestampedGrayFrame(
                                    gray = gray,
                                    sensorTimestampNs = image.timestamp,
                                    systemElapsedNs = sysNs
                                )
                            )
                        }
                    }, handler)
                }
            } else {
                null
            }
            localReader = reader

            val gen = synchronized(lifecycleLock) {
                val nextGen = ++sessionGeneration
                activeOpenSettler = settleOpen
                bgThread = thread
                bgHandler = handler
                previewSurface = surface
                yuvImageReader = reader
                nextGen
            }
            startedGen = gen

            cameraManager.openCamera(
                activeProfile.cameraId,
                object : CameraDevice.StateCallback() {
                    override fun onOpened(device: CameraDevice) {
                        val (surfaceToUse, readerSurface) = synchronized(lifecycleLock) {
                            if (gen != sessionGeneration || previewSurface == null) {
                                null to null
                            } else {
                                cameraDevice = device
                                previewSurface to yuvImageReader?.surface
                            }
                        }
                        if (surfaceToUse == null) {
                            try {
                                device.close()
                            } catch (_: Exception) {
                            }
                            settleOpen()
                            return
                        }
                        settleOpen()
                        createSession(device, surfaceToUse, readerSurface, handler, gen)
                    }

                    override fun onDisconnected(device: CameraDevice) {
                        try {
                            device.close()
                        } catch (_: Exception) {
                        }
                        settleOpen()
                        teardownIfGeneration(gen, errorMessage = null)
                    }

                    override fun onError(device: CameraDevice, error: Int) {
                        try {
                            device.close()
                        } catch (_: Exception) {
                        }
                        settleOpen()
                        val msg = "Camera2 open error code $error"
                        CrashStore.logError("Camera2", msg)
                        teardownIfGeneration(gen, errorMessage = msg)
                    }
                },
                handler
            )
        } catch (e: Exception) {
            settleOpen()
            CrashStore.logError("Camera2", "start() exception: ${e.message}")
            if (startedGen != 0L) {
                teardownIfGeneration(startedGen, errorMessage = e.message)
            } else {
                try {
                    localReader?.close()
                } catch (_: Exception) {
                }
                try {
                    localSurface?.release()
                } catch (_: Exception) {
                }
                localThread?.quitSafely()
                _telemetry.value = _telemetry.value.copy(streaming = false, errorMessage = e.message)
            }
        }
    }

    private fun createSession(
        device: CameraDevice,
        surface: Surface,
        yuvSurface: Surface?,
        handler: Handler,
        gen: Long
    ) {
        if (gen != sessionGeneration) return
        val targets = if (yuvSurface != null) listOf(surface, yuvSurface) else listOf(surface)
        try {
            val outputs = targets.map { OutputConfiguration(it) }
            val executor = Executor { command -> handler.post(command) }
            val sessionConfig = SessionConfiguration(
                SessionConfiguration.SESSION_REGULAR,
                outputs,
                executor,
                object : CameraCaptureSession.StateCallback() {
                    override fun onConfigured(session: CameraCaptureSession) {
                        val accepted = synchronized(lifecycleLock) {
                            if (gen == sessionGeneration && cameraDevice === device && previewSurface != null) {
                                captureSession = session
                                true
                            } else {
                                false
                            }
                        }
                        if (!accepted) {
                            try {
                                session.close()
                            } catch (_: Exception) {
                            }
                            return
                        }
                        applyRepeatingRequest(expectedGeneration = gen)
                        CrashStore.logInfo("Camera2", "Preview session active (cam=${profile.cameraId}, ${profile.previewSize.width}x${profile.previewSize.height})")
                    }

                    override fun onConfigureFailed(session: CameraCaptureSession) {
                        try {
                            session.close()
                        } catch (_: Exception) {
                        }
                        val msg = "Camera2 session configuration failed"
                        CrashStore.logError("Camera2", msg)
                        teardownIfGeneration(gen, errorMessage = msg)
                    }
                }
            )
            device.createCaptureSession(sessionConfig)
        } catch (e: Exception) {
            if (gen == sessionGeneration) {
                CrashStore.logError("Camera2", "createSession exception: ${e.message}")
                teardownIfGeneration(gen, errorMessage = e.message)
            }
        }
    }

    fun updateControls(manualFocus: Boolean, diopters: Float, enableOis: Boolean) {
        val activeProfile = profile
        manualFocusEnabled = manualFocus && activeProfile.supportsManualFocus
        focusDiopters = diopters.coerceIn(0f, activeProfile.minFocusDiopters.coerceAtLeast(0f))
        oisEnabled = enableOis && activeProfile.supportsOis
        // Post Binder IPC onto Camera2LabThread so slider drags never stall the Main Thread
        val handler = synchronized(lifecycleLock) { bgHandler } ?: return
        handler.post { applyRepeatingRequest() }
    }

    private data class ActivePipeline(
        val generation: Long,
        val device: CameraDevice,
        val session: CameraCaptureSession,
        val surface: Surface,
        val yuvSurface: Surface?,
        val handler: Handler
    )

    private data class TeardownSnapshot(
        val session: CameraCaptureSession?,
        val device: CameraDevice?,
        val surface: Surface?,
        val reader: ImageReader?,
        val thread: HandlerThread?,
        val settler: (() -> Unit)?
    )

    private fun applyRepeatingRequest(expectedGeneration: Long? = null) {
        val pipeline = synchronized(lifecycleLock) {
            val gen = sessionGeneration
            if (expectedGeneration != null && gen != expectedGeneration) return
            val device = cameraDevice ?: return
            val session = captureSession ?: return
            val surface = previewSurface ?: return
            val handler = bgHandler ?: return
            ActivePipeline(gen, device, session, surface, yuvImageReader?.surface, handler)
        }

        val activeProfile = profile
        try {
            val req = pipeline.device.createCaptureRequest(CameraDevice.TEMPLATE_PREVIEW).apply {
                addTarget(pipeline.surface)
                pipeline.yuvSurface?.let { addTarget(it) }
                if (manualFocusEnabled) {
                    set(CaptureRequest.CONTROL_AF_MODE, CaptureRequest.CONTROL_AF_MODE_OFF)
                    set(CaptureRequest.LENS_FOCUS_DISTANCE, focusDiopters)
                } else {
                    set(CaptureRequest.CONTROL_AF_MODE, CaptureRequest.CONTROL_AF_MODE_CONTINUOUS_VIDEO)
                }
                if (activeProfile.supportsOis) {
                    set(
                        CaptureRequest.LENS_OPTICAL_STABILIZATION_MODE,
                        if (oisEnabled) CaptureRequest.LENS_OPTICAL_STABILIZATION_MODE_ON
                        else CaptureRequest.LENS_OPTICAL_STABILIZATION_MODE_OFF
                    )
                }
                if (activeProfile.supportsDistortionCorrectionOff) {
                    set(
                        CaptureRequest.DISTORTION_CORRECTION_MODE,
                        CaptureRequest.DISTORTION_CORRECTION_MODE_OFF
                    )
                }
                set(CaptureRequest.CONTROL_VIDEO_STABILIZATION_MODE, CaptureRequest.CONTROL_VIDEO_STABILIZATION_MODE_OFF)
            }

            pipeline.session.setRepeatingRequest(
                req.build(),
                object : CameraCaptureSession.CaptureCallback() {
                    override fun onCaptureCompleted(
                        session: CameraCaptureSession,
                        request: CaptureRequest,
                        result: TotalCaptureResult
                    ) {
                        if (pipeline.generation != sessionGeneration) return
                        val nowMono = SystemClock.elapsedRealtimeNanos()
                        val ts = result.get(CaptureResult.SENSOR_TIMESTAMP) ?: nowMono
                        if (lastFrameNs > 0L && nowMono > lastFrameNs) {
                            val instFps = (1e9 / (nowMono - lastFrameNs)).coerceIn(1.0, 120.0)
                            smoothedFps = if (smoothedFps == 0.0) instFps else 0.9 * smoothedFps + 0.1 * instFps
                        }
                        lastFrameNs = nowMono

                        if (lastEmitNs == 0L || nowMono - lastEmitNs >= 65_000_000L) {
                            lastEmitNs = nowMono
                            val expNs = result.get(CaptureResult.SENSOR_EXPOSURE_TIME) ?: 0L
                            val iso = result.get(CaptureResult.SENSOR_SENSITIVITY) ?: 0
                            val focus = result.get(CaptureResult.LENS_FOCUS_DISTANCE) ?: 0f
                            val ois = result.get(CaptureResult.LENS_OPTICAL_STABILIZATION_MODE) ==
                                CaptureResult.LENS_OPTICAL_STABILIZATION_MODE_ON
                            if (pipeline.generation != sessionGeneration) return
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
                pipeline.handler
            )
        } catch (e: Exception) {
            if (pipeline.generation == sessionGeneration) {
                CrashStore.logWarn("Camera2", "applyRepeatingRequest failed: ${e.message}")
            }
        }
    }

    private fun teardownIfGeneration(expectedGen: Long, errorMessage: String?) {
        val snapshot = synchronized(lifecycleLock) {
            if (expectedGen != sessionGeneration) {
                null
            } else {
                sessionGeneration++
                val snap = TeardownSnapshot(
                    session = captureSession,
                    device = cameraDevice,
                    surface = previewSurface,
                    reader = yuvImageReader,
                    thread = bgThread,
                    settler = activeOpenSettler
                )
                captureSession = null
                cameraDevice = null
                previewSurface = null
                yuvImageReader = null
                bgThread = null
                bgHandler = null
                activeOpenSettler = null
                lastFrameNs = 0L
                lastEmitNs = 0L
                smoothedFps = 0.0
                snap
            }
        } ?: return

        pendingYuvRequest.getAndSet(null)?.deferred?.complete(null)
        try {
            snapshot.session?.close()
        } catch (_: Exception) {
        }
        try {
            snapshot.device?.close()
        } catch (_: Exception) {
        }
        try {
            snapshot.reader?.close()
        } catch (_: Exception) {
        }
        try {
            snapshot.surface?.release()
        } catch (_: Exception) {
        }
        val thread = snapshot.thread
        thread?.quitSafely()
        if (thread != null && Thread.currentThread() !== thread) {
            try {
                thread.join(500)
            } catch (_: InterruptedException) {
                Thread.currentThread().interrupt()
            }
        }
        _telemetry.value = if (errorMessage != null) {
            _telemetry.value.copy(streaming = false, errorMessage = errorMessage)
        } else {
            _telemetry.value.copy(streaming = false)
        }
    }

    fun stop() {
        val snapshot = synchronized(lifecycleLock) {
            sessionGeneration++
            val snap = TeardownSnapshot(
                session = captureSession,
                device = cameraDevice,
                surface = previewSurface,
                reader = yuvImageReader,
                thread = bgThread,
                settler = activeOpenSettler
            )
            captureSession = null
            cameraDevice = null
            previewSurface = null
            yuvImageReader = null
            bgThread = null
            bgHandler = null
            activeOpenSettler = null
            lastFrameNs = 0L
            lastEmitNs = 0L
            smoothedFps = 0.0
            snap
        }

        pendingYuvRequest.getAndSet(null)?.deferred?.complete(null)
        try {
            snapshot.session?.close()
        } catch (_: Exception) {
        }
        try {
            snapshot.device?.close()
        } catch (_: Exception) {
        }

        // Wait for any in-flight openCamera() callback to finish on bgThread and close its stale
        // CameraDevice before releasing the preview surface, ImageReader, and quitting the HandlerThread.
        val thread = snapshot.thread
        if (thread != null && Thread.currentThread() !== thread) {
            val acquired = try {
                openCloseLock.tryAcquire(1500, TimeUnit.MILLISECONDS)
            } catch (_: InterruptedException) {
                Thread.currentThread().interrupt()
                false
            }
            if (acquired) {
                openCloseLock.release()
            } else {
                snapshot.settler?.invoke()
            }
        }

        try {
            snapshot.reader?.close()
        } catch (_: Exception) {
        }
        try {
            snapshot.surface?.release()
        } catch (_: Exception) {
        }
        thread?.quitSafely()
        if (thread != null && Thread.currentThread() !== thread) {
            try {
                thread.join(500)
            } catch (_: InterruptedException) {
                Thread.currentThread().interrupt()
            }
        }
        _telemetry.value = _telemetry.value.copy(streaming = false)
    }

    companion object {
        @Volatile
        private var cachedProfile: CameraHardwareProfile? = null

        /**
         * Converts the Y (luma) plane of a Camera2 YUV_420_888 [Image] directly into a normalized
         * `[0, 1]` portrait [GrayImage] rotated by [sensorOrientationDeg] and center-cropped to
         * `(targetW, targetH)` matching [CameraHardwareProfile.intrinsicsForDisplay].
         */
        private fun yuvImageToPortraitGray(
            image: Image,
            sensorOrientationDeg: Int,
            targetW: Int,
            targetH: Int
        ): GrayImage {
            val plane = image.planes[0]
            val buf = plane.buffer
            val rowStride = plane.rowStride
            val pixelStride = plane.pixelStride
            val imgW = image.width
            val imgH = image.height
            val orient = ((sensorOrientationDeg % 360) + 360) % 360
            val rotated = orient == 90 || orient == 270
            val rotW = if (rotated) imgH else imgW
            val rotH = if (rotated) imgW else imgH

            val scale = maxOf(targetW.toDouble() / rotW.coerceAtLeast(1), targetH.toDouble() / rotH.coerceAtLeast(1))
            val offX = (targetW - rotW * scale) * 0.5
            val offY = (targetH - rotH * scale) * 0.5

            val out = FloatArray(targetW * targetH)
            val inv255 = 1f / 255f
            val bufLimit = buf.limit()
            for (dy in 0 until targetH) {
                val ry = ((dy + 0.5 - offY) / scale).toInt().coerceIn(0, rotH - 1)
                val rowOff = dy * targetW
                for (dx in 0 until targetW) {
                    val rx = ((dx + 0.5 - offX) / scale).toInt().coerceIn(0, rotW - 1)
                    val sx: Int
                    val sy: Int
                    when (orient) {
                        90 -> {
                            sx = ry
                            sy = imgH - 1 - rx
                        }
                        180 -> {
                            sx = imgW - 1 - rx
                            sy = imgH - 1 - ry
                        }
                        270 -> {
                            sx = imgW - 1 - ry
                            sy = rx
                        }
                        else -> {
                            sx = rx
                            sy = ry
                        }
                    }
                    val idx = sy * rowStride + sx * pixelStride
                    val yVal = if (idx in 0 until bufLimit) (buf.get(idx).toInt() and 0xFF) else 0
                    out[rowOff + dx] = yVal * inv255
                }
            }
            return GrayImage(targetW, targetH, out)
        }
    }
}
