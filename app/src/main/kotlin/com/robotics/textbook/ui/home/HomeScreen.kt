package com.robotics.textbook.ui.home

import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.clickable
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.lazy.LazyColumn
import androidx.compose.foundation.lazy.items
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.filled.Build
import androidx.compose.material.icons.filled.Warning
import androidx.compose.material3.ExperimentalMaterial3Api
import androidx.compose.material3.Icon
import androidx.compose.material3.IconButton
import androidx.compose.material3.Scaffold
import androidx.compose.material3.Text
import androidx.compose.material3.TopAppBar
import androidx.compose.material3.TopAppBarDefaults
import androidx.compose.runtime.Composable
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import com.robotics.textbook.BuildConfig
import com.robotics.textbook.diagnostics.CrashStore
import com.robotics.textbook.diagnostics.DeviceCapabilitiesReport
import com.robotics.textbook.ui.theme.LabColors
import com.robotics.textbook.ui.theme.LabIcons

data class ChapterEntry(
    val number: Int,
    val title: String,
    val subtitle: String,
    val concepts: String,
    val available: Boolean
)

private val TRACK_1_CHAPTERS = listOf(
    ChapterEntry(
        number = 1,
        title = "Sensor Physics & Coordinate Frames",
        subtitle = "Live 3D specific force, angular velocity, and geomagnetic field vectors.",
        concepts = "Body vs ENU frame • f = Rᵀ(a − g) • ω ∈ so(3) • Dip angle",
        available = true
    ),
    ChapterEntry(
        number = 2,
        title = "Rotations & the SO(3) Manifold",
        subtitle = "Euler gimbal lock vs exponential map integration & Lie algebra ball.",
        concepts = "SO(3) • exp / log • Rodrigues • Non-commutativity",
        available = true
    ),
    ChapterEntry(
        number = 3,
        title = "Sensor Noise, Bias & Calibration",
        subtitle = "3D magnetometer ellipsoid fitting, gyro bias removal & Allan deviation.",
        concepts = "Hard/Soft iron • Allan variance • Random walk",
        available = true
    ),
    ChapterEntry(
        number = 4,
        title = "Static Attitude Determination",
        subtitle = "Instantaneous orientation from gravity & magnetic north (no integration).",
        concepts = "Wahba's problem • TRIAD • SVD • Linear accel disturbance",
        available = true
    ),
    ChapterEntry(
        number = 5,
        title = "Filtering on Manifolds (ES-EKF)",
        subtitle = "Complementary filter & Error-State EKF with live Q/R sliders & uncertainty cones.",
        concepts = "ES-EKF • ⊞ / ⊟ perturbations • Observability",
        available = true
    )
)

private val TRACK_2_CHAPTERS = listOf(
    ChapterEntry(
        number = 6,
        title = "Pinhole Camera, SE(3) & Distortion",
        subtitle = "6-DOF rigid poses, intrinsic matrix K, Brown–Conrady distortion & live Camera2 optics.",
        concepts = "SE(3) • P = K[R|t] • k₁/p₁ distortion • Ray unprojection",
        available = true
    ),
    ChapterEntry(
        number = 7,
        title = "Planar Homographies & DLT",
        subtitle = "Projective plane P², normalized DLT, 4-point rectification & planar AR overlay.",
        concepts = "H ∈ PGL(3) • Hartley DLT • Decomposition",
        available = true
    ),
    ChapterEntry(
        number = 8,
        title = "Camera Calibration (Zhang's Method)",
        subtitle = "Absolute conic ω = K⁻ᵀK⁻¹, Schur-LM refinement & 3-mode live calibration.",
        concepts = "IAC ω • Checkerboard snap • Pure-rotation H",
        available = true
    ),
    ChapterEntry(
        number = 9,
        title = "Epipolar Geometry (E, F) & Triangulation",
        subtitle = "Essential & Fundamental matrices, 8-point RANSAC, live epipolar lines & 3D points.",
        concepts = "x′ᵀFx = 0 • E = [t]×R • DLT Triangulation",
        available = true
    ),
    ChapterEntry(
        number = 10,
        title = "Visual-Inertial Fusion & SE(3) Optimization",
        subtitle = "Camera–IMU extrinsics, PnP on SE(3), IMU preintegration & metric scale recovery.",
        concepts = "Huber SE(3) PnP • Preintegration • VIO scale",
        available = true
    )
)

@OptIn(ExperimentalMaterial3Api::class)
@Composable
fun HomeScreen(
    capabilities: DeviceCapabilitiesReport,
    onOpenChapter: (Int) -> Unit,
    onOpenDiagnostics: () -> Unit
) {
    val lastCrash by CrashStore.lastCrash.collectAsState()
    val imuStreams = capabilities.sensors.filter { it.isImuStream }
    val imuReadyCount = imuStreams.count { it.present }
    val imuTotalCount = imuStreams.size

    Scaffold(
        containerColor = LabColors.Background,
        topBar = {
            TopAppBar(
                title = {
                    Column {
                        Text(
                            text = "Robotics Visual Textbook",
                            fontSize = 18.sp,
                            fontWeight = FontWeight.Bold
                        )
                        Text(
                            text = "v${BuildConfig.VERSION_NAME} • Interactive Lab Edition",
                            color = LabColors.TextSecondary,
                            fontSize = 11.sp,
                            fontFamily = FontFamily.Monospace
                        )
                    }
                },
                actions = {
                    IconButton(onClick = onOpenDiagnostics) {
                        Icon(
                            Icons.Default.Build,
                            contentDescription = "Hardware & Diagnostics",
                            tint = if (lastCrash != null) LabColors.Danger else LabColors.Accent
                        )
                    }
                },
                colors = TopAppBarDefaults.topAppBarColors(
                    containerColor = LabColors.Surface,
                    titleContentColor = LabColors.TextPrimary
                )
            )
        }
    ) { padding ->
        LazyColumn(
            modifier = Modifier
                .fillMaxSize()
                .padding(padding)
                .padding(horizontal = 16.dp),
            verticalArrangement = Arrangement.spacedBy(12.dp)
        ) {
            item { Spacer(modifier = Modifier.height(4.dp)) }

            // Captured crash alert banner
            if (lastCrash != null) {
                item {
                    Row(
                        modifier = Modifier
                            .fillMaxWidth()
                            .clip(RoundedCornerShape(12.dp))
                            .background(LabColors.Danger.copy(alpha = 0.14f))
                            .border(1.dp, LabColors.Danger.copy(alpha = 0.65f), RoundedCornerShape(12.dp))
                            .clickable(onClick = onOpenDiagnostics)
                            .padding(14.dp),
                        horizontalArrangement = Arrangement.spacedBy(10.dp),
                        verticalAlignment = Alignment.CenterVertically
                    ) {
                        Icon(Icons.Default.Warning, contentDescription = null, tint = LabColors.DangerText)
                        Column(modifier = Modifier.weight(1f)) {
                            Text("Previous Crash Captured", color = LabColors.DangerText, fontWeight = FontWeight.Bold, fontSize = 13.sp)
                            Text("Tap to inspect & copy stack trace in Diagnostics.", color = LabColors.TextSecondary, fontSize = 12.sp)
                        }
                        Icon(LabIcons.ChevronRight, contentDescription = null, tint = LabColors.DangerText)
                    }
                }
            }

            // Hardware Readiness Card
            item {
                Row(
                    modifier = Modifier
                        .fillMaxWidth()
                        .clip(RoundedCornerShape(14.dp))
                        .background(LabColors.Surface)
                        .border(1.dp, LabColors.Border, RoundedCornerShape(14.dp))
                        .clickable(onClick = onOpenDiagnostics)
                        .padding(14.dp),
                    verticalAlignment = Alignment.CenterVertically,
                    horizontalArrangement = Arrangement.SpaceBetween
                ) {
                    Column(modifier = Modifier.weight(1f), verticalArrangement = Arrangement.spacedBy(2.dp)) {
                        Text(
                            text = capabilities.deviceModel,
                            color = LabColors.TextPrimary,
                            fontWeight = FontWeight.SemiBold,
                            fontSize = 14.sp
                        )
                        Text(
                            text = "Android ${capabilities.androidVersion} • OpenGL ES ${capabilities.glesVersion} • $imuReadyCount/$imuTotalCount IMU streams • ${capabilities.cameras.size} cameras",
                            color = LabColors.TextSecondary,
                            fontSize = 11.5.sp
                        )
                    }
                    Icon(LabIcons.ChevronRight, contentDescription = null, tint = LabColors.Accent)
                }
            }

            // Track 1 Section Header
            item {
                Text(
                    text = "TRACK 1 — IMU, LIE THEORY & 3D VISUALIZATION",
                    color = LabColors.Accent,
                    fontSize = 11.5.sp,
                    fontWeight = FontWeight.Bold,
                    letterSpacing = 1.sp,
                    modifier = Modifier.padding(top = 6.dp)
                )
            }

            items(TRACK_1_CHAPTERS) { chapter ->
                ChapterCard(
                    chapter = chapter,
                    onClick = { if (chapter.available) onOpenChapter(chapter.number) }
                )
            }

            // Track 2 Section Header
            item {
                Text(
                    text = "TRACK 2 — CAMERA2, PROJECTIVE GEOMETRY & VISION",
                    color = LabColors.Accent,
                    fontSize = 11.5.sp,
                    fontWeight = FontWeight.Bold,
                    letterSpacing = 1.sp,
                    modifier = Modifier.padding(top = 10.dp)
                )
            }

            items(TRACK_2_CHAPTERS) { chapter ->
                ChapterCard(
                    chapter = chapter,
                    onClick = { if (chapter.available) onOpenChapter(chapter.number) }
                )
            }

            item { Spacer(modifier = Modifier.height(24.dp)) }
        }
    }
}

@Composable
private fun ChapterCard(
    chapter: ChapterEntry,
    onClick: () -> Unit
) {
    val shape = RoundedCornerShape(14.dp)
    val borderColor = if (chapter.available) LabColors.Accent.copy(alpha = 0.65f) else LabColors.Border
    val bgColor = if (chapter.available) LabColors.Surface else LabColors.Surface.copy(alpha = 0.55f)

    Row(
        modifier = Modifier
            .fillMaxWidth()
            .clip(shape)
            .background(bgColor)
            .border(1.dp, borderColor, shape)
            .clickable(enabled = chapter.available, onClick = onClick)
            .padding(14.dp),
        horizontalArrangement = Arrangement.spacedBy(12.dp),
        verticalAlignment = Alignment.CenterVertically
    ) {
        Box(
            modifier = Modifier
                .background(
                    if (chapter.available) LabColors.Accent.copy(alpha = 0.16f) else LabColors.SurfaceVariant,
                    RoundedCornerShape(10.dp)
                )
                .padding(horizontal = 11.dp, vertical = 8.dp),
            contentAlignment = Alignment.Center
        ) {
            Text(
                text = com.robotics.textbook.ui.theme.fmt("%02d", chapter.number),
                color = if (chapter.available) LabColors.Accent else LabColors.TextSecondary,
                fontFamily = FontFamily.Monospace,
                fontWeight = FontWeight.Bold,
                fontSize = 15.sp
            )
        }

        Column(modifier = Modifier.weight(1f), verticalArrangement = Arrangement.spacedBy(3.dp)) {
            Row(
                verticalAlignment = Alignment.CenterVertically,
                horizontalArrangement = Arrangement.spacedBy(8.dp)
            ) {
                Text(
                    text = chapter.title,
                    color = if (chapter.available) LabColors.TextPrimary else LabColors.TextSecondary,
                    fontSize = 14.5.sp,
                    fontWeight = FontWeight.SemiBold,
                    modifier = Modifier.weight(1f, fill = false)
                )
                if (chapter.available) {
                    Text(
                        text = "LIVE",
                        color = LabColors.Success,
                        fontSize = 10.sp,
                        fontWeight = FontWeight.Bold,
                        fontFamily = FontFamily.Monospace,
                        modifier = Modifier
                            .background(LabColors.Success.copy(alpha = 0.15f), RoundedCornerShape(4.dp))
                            .padding(horizontal = 5.dp, vertical = 1.dp)
                    )
                }
            }
            Text(
                text = chapter.subtitle,
                color = LabColors.TextSecondary,
                fontSize = 12.sp,
                lineHeight = 16.sp
            )
            Text(
                text = chapter.concepts,
                color = if (chapter.available) LabColors.Accent.copy(alpha = 0.85f) else LabColors.TextSecondary.copy(alpha = 0.65f),
                fontSize = 11.sp,
                fontFamily = FontFamily.Monospace
            )
        }

        if (chapter.available) {
            Icon(LabIcons.ChevronRight, contentDescription = null, tint = LabColors.Accent)
        }
    }
}
