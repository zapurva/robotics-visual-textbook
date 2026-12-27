package com.robotics.textbook.ui.chapters

import androidx.lifecycle.ViewModel
import androidx.lifecycle.viewModelScope
import com.robotics.textbook.math.AllanAnalysisResult
import com.robotics.textbook.math.AllanVarianceCalculator
import com.robotics.textbook.math.Chapter2ManifoldEngine
import com.robotics.textbook.math.ErrorStateEkf
import com.robotics.textbook.math.MagnetometerCalibrationResult
import com.robotics.textbook.math.MagnetometerCalibrator
import com.robotics.textbook.math.MahonyComplementaryFilter
import com.robotics.textbook.math.ManifoldLabState
import com.robotics.textbook.math.SO3
import com.robotics.textbook.math.So3Integrator
import com.robotics.textbook.math.Vec3
import com.robotics.textbook.sensors.Vec3RingBuffer
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.Job
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.launch
import kotlinx.coroutines.withContext
import kotlin.math.PI

/**
 * Configuration-change-surviving state holders (ViewModels) for Chapters 2–5 so long-running
 * captures (1,200-pt magnetometer clouds, multi-minute Allan buffers, gyro bias calibration,
 * and 6-DOF ES-EKF covariance matrices) are never wiped on theme/font/split-screen changes,
 * and heavy computations run off the Main Thread on [Dispatchers.Default].
 */

data class BiasCalUiState(
    val calibrating: Boolean = false,
    val sampleCount: Int = 0
)

class Chapter2LabViewModel : ViewModel() {
    val engine = Chapter2ManifoldEngine()
    val phiTrailBuffer = Vec3RingBuffer(240)
    val labStateFlow = MutableStateFlow(ManifoldLabState())
    val biasCalFlow = MutableStateFlow(BiasCalUiState())

    var lastTsNs: Long = 0L
    var lastUiEmitNs: Long = 0L
    var lastTrailEmitNs: Long = 0L
    var collectingBias: Boolean = false
    var biasSum: Vec3 = Vec3.ZERO
    var biasSamples: Int = 0
    var biasStartNs: Long = 0L
}

data class Chapter3MagUiState(
    val cloud: List<Vec3> = emptyList(),
    val octants: Int = 0,
    val latest: Vec3 = Vec3(0.0, 25.0, -40.0),
    val calibration: MagnetometerCalibrationResult? = null,
    val fitting: Boolean = false
)

data class GyroBiasLabState(
    val rRaw: SO3 = SO3.IDENTITY,
    val rCal: SO3 = SO3.IDENTITY,
    val rawDriftDeg: Double = 0.0,
    val calDriftDeg: Double = 0.0,
    val elapsedSec: Double = 0.0,
    val estimatedBias: Vec3 = Vec3.ZERO,
    val androidBias: Vec3 = Vec3.ZERO,
    val calibrating: Boolean = false
)

data class Chapter3AllanUiState(
    val sampleCount: Int = 0,
    val analysis: AllanAnalysisResult? = null,
    val computing: Boolean = false
)

class Chapter3LabViewModel : ViewModel() {
    // --- Mag Ellipsoid ---
    val magLock = Any()
    val magRawList = ArrayList<Vec3>(1200)
    var magOctantMask: Int = 0
    var magLastEmitNs: Long = 0L
    var magCloudDirty: Boolean = false
    val magUiFlow = MutableStateFlow(Chapter3MagUiState())
    private var fitJob: Job? = null

    /** O(1) incremental octant bitmask update as each magnetometer point arrives. */
    fun addMagSampleLocked(rawMag: Vec3): Boolean {
        if (magRawList.size >= 1200) return false
        val last = magRawList.lastOrNull()
        if (last != null && (rawMag - last).norm() < 2.2) return false
        magRawList.add(rawMag)
        val bit = (if (rawMag.x >= 0.0) 1 else 0) or
            (if (rawMag.y >= 0.0) 2 else 0) or
            (if (rawMag.z >= 0.0) 4 else 0)
        magOctantMask = magOctantMask or (1 shl bit)
        magCloudDirty = true
        return true
    }

    fun clearMagCloud() {
        fitJob?.cancel()
        synchronized(magLock) {
            magRawList.clear()
            magOctantMask = 0
            magCloudDirty = false
        }
        magUiFlow.value = magUiFlow.value.copy(
            cloud = emptyList(),
            octants = 0,
            calibration = null,
            fitting = false
        )
    }

    fun fitMagEllipsoidAsync(onSuccess: () -> Unit) {
        val pts = synchronized(magLock) { ArrayList(magRawList) }
        if (pts.size < 12) return
        fitJob?.cancel()
        magUiFlow.value = magUiFlow.value.copy(fitting = true)
        fitJob = viewModelScope.launch {
            val result = withContext(Dispatchers.Default) {
                MagnetometerCalibrator.fit(pts)
            }
            magUiFlow.value = magUiFlow.value.copy(calibration = result, fitting = false)
            if (result != null) onSuccess()
        }
    }

    // --- Gyro Bias ---
    val gyroLock = Any()
    val gyroRawInt = So3Integrator()
    val gyroCalInt = So3Integrator()
    val gyroStateFlow = MutableStateFlow(GyroBiasLabState())
    var gyroLastTsNs = 0L
    var gyroStartTsNs = 0L
    var gyroLastEmitNs = 0L
    var gyroEstBias = Vec3.ZERO
    var gyroCollecting = false
    var gyroCalStartNs = 0L
    var gyroCalSum = Vec3.ZERO
    var gyroCalCount = 0

    // --- Allan Deviation ---
    val allanLock = Any()
    val allanSamples = ArrayList<Vec3>(20_000)
    var allanStartNs = 0L
    var allanLastNs = 0L
    val allanUiFlow = MutableStateFlow(Chapter3AllanUiState())
    private var allanJob: Job? = null

    fun clearAllan() {
        allanJob?.cancel()
        synchronized(allanLock) {
            allanSamples.clear()
            allanStartNs = 0L
            allanLastNs = 0L
        }
        allanUiFlow.value = Chapter3AllanUiState()
    }

    fun evaluateAllanAsync(minSamples: Int = 30) {
        val (copy, rateHz) = synchronized(allanLock) {
            val n = allanSamples.size
            val dtTotal = ((allanLastNs - allanStartNs) * 1e-9).coerceAtLeast(1e-3)
            val fs = if (n > 5) (n - 1) / dtTotal else 0.0
            ArrayList(allanSamples) to fs
        }
        allanUiFlow.value = allanUiFlow.value.copy(sampleCount = copy.size)
        if (copy.size < minSamples || rateHz <= 1.0) return

        allanJob?.cancel()
        allanUiFlow.value = allanUiFlow.value.copy(computing = true)
        allanJob = viewModelScope.launch {
            val result = withContext(Dispatchers.Default) {
                AllanVarianceCalculator.compute(copy, sampleRateHz = rateHz)
            }
            allanUiFlow.value = allanUiFlow.value.copy(
                sampleCount = copy.size,
                analysis = result,
                computing = false
            )
        }
    }
}

class Chapter4LabViewModel : ViewModel() {
    val gyroLock = Any()
    val gyroIntegrator = So3Integrator()
    val gyroRotFlow = MutableStateFlow(SO3.IDENTITY)
    var lastTsNs = 0L
    var lastEmitNs = 0L
    var syncedToStatic = false
}

data class FusionLabState(
    val rEkf: SO3 = SO3.IDENTITY,
    val rMahony: SO3 = SO3.IDENTITY,
    val rGyro: SO3 = SO3.IDENTITY,
    val rStatic: SO3 = SO3.IDENTITY,
    val ekfBias: Vec3 = Vec3.ZERO,
    val mahonyBias: Vec3 = Vec3.ZERO,
    val sigmasDeg: Vec3 = Vec3(5.0, 5.0, 5.0),
    val upEllipse: List<Vec3> = emptyList(),
    val fwdEllipse: List<Vec3> = emptyList(),
    val accelInnov: Double = 0.0,
    val magInnov: Double = 0.0,
    val accelGated: Boolean = false,
    val magFallbackActive: Boolean = false
)

class Chapter5LabViewModel : ViewModel() {
    val filterLock = Any()
    val ekf = ErrorStateEkf(gyroNoiseSigma = 0.025, biasWalkSigma = 0.015, accelMeasSigma = 0.12, magMeasSigma = 0.22)
    val mahony = MahonyComplementaryFilter(kp = 1.6, ki = 0.45)
    val pureGyro = So3Integrator()
    val stateFlow = MutableStateFlow(FusionLabState())

    var lastGyroNs = 0L
    var lastAccelUpdateNs = 0L
    var lastEmitNs = 0L
    var firstAccelNs = 0L
    var latestAccel = Vec3(0.0, 0.0, 9.81)
    var latestMag = Vec3(0.0, 25.0, -40.0)
    var hasRealAccel = false
    var hasRealMag = false
    var refDipRad = 30.0 * PI / 180.0
    var initialized = false
    var magFallbackTriggered = false
    @Volatile var hasMagHardware = true
    @Volatile var syntheticBiasActive = false
}

// =================================================================================================
// TRACK 2 VIEWMODELS (Chapters 7–10) — survive configuration changes & cancel jobs in onCleared()
// =================================================================================================

data class PureRotPairRecord(
    val ransac: com.robotics.textbook.math.RansacHomographyResult
)

data class LiveStereoResult(
    val bmp1: android.graphics.Bitmap,
    val bmp2: android.graphics.Bitmap,
    val ransac: com.robotics.textbook.math.RansacFundamentalResult,
    val decomp: com.robotics.textbook.math.EssentialDecompositionResult,
    val totalMatches: Int
)

data class LiveVioCaptureResult(
    val inliers02: Int,
    val sharedPnPCount: Int,
    val usedPnPForKf1: Boolean,
    val pnpRmsPx: Double,
    val visRotDeg: Double,
    val imuRotDeg: Double,
    val handEyeConsistencyDeg: Double,
    val pre01: com.robotics.textbook.math.ImuPreintegration,
    val pre12: com.robotics.textbook.math.ImuPreintegration,
    val scaleResult: com.robotics.textbook.math.VioScaleInitResult?,
    val baselineMeters: Double,
    val medianDepthMeters: Double,
    val metricCloudWorld: List<Vec3>,
    val cameraPosesWorld: List<com.robotics.textbook.math.SE3>
)

class Chapter7LabViewModel : ViewModel() {
    val frozenBitmapState = androidx.compose.runtime.mutableStateOf<android.graphics.Bitmap?>(null)
    val rectifiedBitmapState = androidx.compose.runtime.mutableStateOf<android.graphics.Bitmap?>(null)
    val photoCornersState = androidx.compose.runtime.mutableStateOf(
        listOf(
            com.robotics.textbook.math.Vec2(0.24, 0.25),
            com.robotics.textbook.math.Vec2(0.76, 0.25),
            com.robotics.textbook.math.Vec2(0.82, 0.75),
            com.robotics.textbook.math.Vec2(0.18, 0.75)
        )
    )
    var rectifyJob: Job? = null

    override fun onCleared() {
        rectifyJob?.cancel()
        rectifyJob = null
        frozenBitmapState.value = null
        rectifiedBitmapState.value = null
        super.onCleared()
    }
}

class Chapter8LabViewModel : ViewModel() {
    val frozenBitmapState = androidx.compose.runtime.mutableStateOf<android.graphics.Bitmap?>(null)
    val frozenGrayState = androidx.compose.runtime.mutableStateOf<com.robotics.textbook.math.GrayImage?>(null)
    val dragCornersState = androidx.compose.runtime.mutableStateOf(
        listOf(
            com.robotics.textbook.math.Vec2(0.22, 0.24),
            com.robotics.textbook.math.Vec2(0.78, 0.24),
            com.robotics.textbook.math.Vec2(0.82, 0.76),
            com.robotics.textbook.math.Vec2(0.18, 0.76)
        )
    )

    // Mode 1: Any Plane
    val anyPlaneViewsState = androidx.compose.runtime.mutableStateOf<List<com.robotics.textbook.math.PlanarCalibrationView>>(emptyList())
    val anyPlaneZhangState = androidx.compose.runtime.mutableStateOf<com.robotics.textbook.math.ZhangClosedFormResult?>(null)
    val anyPlaneLmState = androidx.compose.runtime.mutableStateOf<com.robotics.textbook.math.CalibrationLmResult?>(null)

    // Mode 2: Guided Checkerboard
    val snappedCornersState = androidx.compose.runtime.mutableStateOf<List<com.robotics.textbook.math.CheckerboardCorner>?>(null)
    val checkerViewsState = androidx.compose.runtime.mutableStateOf<List<com.robotics.textbook.math.PlanarCalibrationView>>(emptyList())
    val checkerZhangState = androidx.compose.runtime.mutableStateOf<com.robotics.textbook.math.ZhangClosedFormResult?>(null)
    val checkerLmState = androidx.compose.runtime.mutableStateOf<com.robotics.textbook.math.CalibrationLmResult?>(null)

    // Mode 3: Pure Rotation
    val anchorGrayState = androidx.compose.runtime.mutableStateOf<com.robotics.textbook.math.GrayImage?>(null)
    val anchorFeaturesState = androidx.compose.runtime.mutableStateOf<List<com.robotics.textbook.math.Vec2>>(emptyList())
    val rotPairsState = androidx.compose.runtime.mutableStateOf<List<PureRotPairRecord>>(emptyList())
    val latestPairPreviewBitmapState = androidx.compose.runtime.mutableStateOf<androidx.compose.ui.graphics.ImageBitmap?>(null)
    val pureRotResultState = androidx.compose.runtime.mutableStateOf<com.robotics.textbook.math.PureRotationCalibrationResult?>(null)
    val rotStatusMsgState = androidx.compose.runtime.mutableStateOf<String?>(null)

    var activeJob: Job? = null

    override fun onCleared() {
        activeJob?.cancel()
        activeJob = null
        frozenBitmapState.value = null
        latestPairPreviewBitmapState.value = null
        super.onCleared()
    }
}

class Chapter9LabViewModel : ViewModel() {
    val view1BmpState = androidx.compose.runtime.mutableStateOf<android.graphics.Bitmap?>(null)
    val view1GrayState = androidx.compose.runtime.mutableStateOf<com.robotics.textbook.math.GrayImage?>(null)
    val view1FeatsState = androidx.compose.runtime.mutableStateOf<List<com.robotics.textbook.math.Vec2>>(emptyList())
    val stereoResultState = androidx.compose.runtime.mutableStateOf<LiveStereoResult?>(null)
    val tappedLeftNormState = androidx.compose.runtime.mutableStateOf<com.robotics.textbook.math.Vec2?>(null)
    val statusMsgState = androidx.compose.runtime.mutableStateOf<String?>(null)

    var activeJob: Job? = null

    override fun onCleared() {
        activeJob?.cancel()
        activeJob = null
        view1BmpState.value = null
        stereoResultState.value = null
        super.onCleared()
    }
}

class Chapter10LabViewModel : ViewModel() {
    val liveResultState = androidx.compose.runtime.mutableStateOf<LiveVioCaptureResult?>(null)
    val statusTextState = androidx.compose.runtime.mutableStateOf(
        "Hold steady aimed at a textured 3D desk/room, tap Start, then sidestep 25–40 cm sideways over 1.6 s."
    )
    var activeCaptureJob: Job? = null

    override fun onCleared() {
        activeCaptureJob?.cancel()
        activeCaptureJob = null
        super.onCleared()
    }
}

