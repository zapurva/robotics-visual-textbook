package com.robotics.textbook.diagnostics

import android.content.ClipData
import android.content.ClipboardManager
import android.content.Context
import android.os.Build
import android.widget.Toast
import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.layout.Arrangement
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
import androidx.compose.material.icons.automirrored.filled.ArrowBack
import androidx.compose.material.icons.filled.Delete
import androidx.compose.material3.ExperimentalMaterial3Api
import androidx.compose.material3.Icon
import androidx.compose.material3.IconButton
import androidx.compose.material3.Scaffold
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.material3.TopAppBar
import androidx.compose.material3.TopAppBarDefaults
import androidx.compose.runtime.Composable
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import com.robotics.textbook.ui.theme.LabColors
import com.robotics.textbook.ui.theme.LabIcons
import java.util.Locale

@OptIn(ExperimentalMaterial3Api::class)
@Composable
fun DiagnosticsScreen(
    report: DeviceCapabilitiesReport,
    onBack: () -> Unit
) {
    val context = LocalContext.current
    val logs by CrashStore.logs.collectAsState()
    val lastCrash by CrashStore.lastCrash.collectAsState()
    val lastCrashTime by CrashStore.lastCrashTime.collectAsState()

    fun copyToClipboard(label: String, text: String) {
        val cm = context.getSystemService(Context.CLIPBOARD_SERVICE) as? ClipboardManager ?: return
        cm.setPrimaryClip(ClipData.newPlainText(label, text))
        if (Build.VERSION.SDK_INT <= Build.VERSION_CODES.S_V2) {
            Toast.makeText(context, "Copied $label to clipboard", Toast.LENGTH_SHORT).show()
        }
    }

    Scaffold(
        containerColor = LabColors.Background,
        topBar = {
            TopAppBar(
                title = { Text("Hardware & Diagnostics", fontSize = 17.sp, fontWeight = FontWeight.SemiBold) },
                navigationIcon = {
                    IconButton(onClick = onBack) {
                        Icon(Icons.AutoMirrored.Filled.ArrowBack, contentDescription = "Back")
                    }
                },
                actions = {
                    IconButton(onClick = {
                        copyToClipboard("diagnostics", CrashStore.exportAllText(report.toPlainText()))
                    }) {
                        Icon(LabIcons.ContentCopy, contentDescription = "Copy All")
                    }
                },
                colors = TopAppBarDefaults.topAppBarColors(
                    containerColor = LabColors.Surface,
                    titleContentColor = LabColors.TextPrimary,
                    navigationIconContentColor = LabColors.TextPrimary,
                    actionIconContentColor = LabColors.Accent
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

            // Last Crash Card (if any)
            val crash = lastCrash
            if (crash != null) {
                item {
                    Column(
                        modifier = Modifier
                            .fillMaxWidth()
                            .background(LabColors.Danger.copy(alpha = 0.12f), RoundedCornerShape(12.dp))
                            .border(1.dp, LabColors.Danger.copy(alpha = 0.6f), RoundedCornerShape(12.dp))
                            .padding(14.dp),
                        verticalArrangement = Arrangement.spacedBy(8.dp)
                    ) {
                        Row(
                            modifier = Modifier.fillMaxWidth(),
                            horizontalArrangement = Arrangement.SpaceBetween,
                            verticalAlignment = Alignment.CenterVertically
                        ) {
                            Text(
                                text = "Captured Crash (${lastCrashTime ?: ""})",
                                color = LabColors.Danger,
                                fontWeight = FontWeight.Bold,
                                fontSize = 14.sp
                            )
                            Row {
                                TextButton(onClick = { copyToClipboard("crash trace", crash) }) {
                                    Text("Copy", color = LabColors.Accent)
                                }
                                IconButton(onClick = { CrashStore.clearLastCrash() }) {
                                    Icon(Icons.Default.Delete, contentDescription = "Clear", tint = LabColors.TextSecondary)
                                }
                            }
                        }
                        Text(
                            text = crash,
                            color = LabColors.TextPrimary,
                            fontSize = 11.sp,
                            fontFamily = FontFamily.Monospace,
                            lineHeight = 15.sp
                        )
                    }
                }
            }

            // Device Summary
            item {
                SectionCard("Device & Graphics") {
                    KeyValueRow("Model", report.deviceModel)
                    KeyValueRow("OS", "Android ${report.androidVersion} (API ${report.apiLevel})")
                    KeyValueRow("OpenGL ES", report.glesVersion)
                }
            }

            // IMU & Magnetometer Sensors
            item {
                SectionCard("Inertial & Magnetic Sensors (Track 1)") {
                    report.sensors.forEach { s ->
                        Column(
                            modifier = Modifier
                                .fillMaxWidth()
                                .padding(vertical = 4.dp)
                        ) {
                            Row(
                                modifier = Modifier.fillMaxWidth(),
                                horizontalArrangement = Arrangement.SpaceBetween
                            ) {
                                Text(s.label, color = LabColors.TextPrimary, fontSize = 13.sp, fontWeight = FontWeight.Medium)
                                Text(
                                    text = if (s.present) "${String.format(Locale.US, "%.0f", s.maxRateHz)} Hz max" else "MISSING",
                                    color = if (s.present) LabColors.Success else LabColors.Danger,
                                    fontSize = 12.sp,
                                    fontFamily = FontFamily.Monospace
                                )
                            }
                            if (s.present) {
                                Text(
                                    text = "${s.name} • ${s.vendor} • range ±${String.format(Locale.US, "%.1f", s.maxRange)}",
                                    color = LabColors.TextSecondary,
                                    fontSize = 11.sp
                                )
                            }
                        }
                    }
                }
            }

            // Camera2 Readiness (Track 2 Preview)
            item {
                SectionCard("Camera2 Readiness (Track 2)") {
                    if (report.cameras.isEmpty()) {
                        Text("No Camera2 metadata detected", color = LabColors.TextSecondary, fontSize = 12.sp)
                    } else {
                        report.cameras.forEach { c ->
                            Column(modifier = Modifier.padding(vertical = 4.dp)) {
                                Row(
                                    modifier = Modifier.fillMaxWidth(),
                                    horizontalArrangement = Arrangement.SpaceBetween
                                ) {
                                    Text("Camera ${c.id} (${c.facing})", color = LabColors.TextPrimary, fontSize = 13.sp, fontWeight = FontWeight.Medium)
                                    Text(c.hardwareLevel, color = LabColors.Accent, fontSize = 12.sp, fontFamily = FontFamily.Monospace)
                                }
                                Text(
                                    text = "Timestamp: ${c.timestampSource} • f = ${c.focalLengthsMm}",
                                    color = LabColors.TextSecondary,
                                    fontSize = 11.sp
                                )
                            }
                        }
                    }
                }
            }

            // Runtime Log Header
            item {
                Text(
                    text = "Runtime Logs (${logs.size})",
                    color = LabColors.TextSecondary,
                    fontSize = 13.sp,
                    fontWeight = FontWeight.SemiBold,
                    modifier = Modifier.padding(top = 4.dp)
                )
            }

            items(logs.reversed()) { entry ->
                val levelColor = when (entry.level) {
                    "ERROR" -> LabColors.Danger
                    "WARN" -> LabColors.Accel
                    else -> LabColors.Accent
                }
                Text(
                    text = "${entry.timestamp} [${entry.level}/${entry.tag}] ${entry.message}",
                    color = levelColor.copy(alpha = 0.9f),
                    fontSize = 11.sp,
                    fontFamily = FontFamily.Monospace,
                    lineHeight = 15.sp
                )
            }

            item { Spacer(modifier = Modifier.height(24.dp)) }
        }
    }
}

@Composable
private fun SectionCard(title: String, content: @Composable () -> Unit) {
    Column(
        modifier = Modifier
            .fillMaxWidth()
            .background(LabColors.Surface, RoundedCornerShape(14.dp))
            .border(1.dp, LabColors.Border, RoundedCornerShape(14.dp))
            .padding(14.dp),
        verticalArrangement = Arrangement.spacedBy(6.dp)
    ) {
        Text(title, color = LabColors.Accent, fontSize = 13.sp, fontWeight = FontWeight.Bold)
        content()
    }
}

@Composable
private fun KeyValueRow(key: String, value: String) {
    Row(
        modifier = Modifier.fillMaxWidth(),
        horizontalArrangement = Arrangement.SpaceBetween
    ) {
        Text(key, color = LabColors.TextSecondary, fontSize = 13.sp)
        Text(value, color = LabColors.TextPrimary, fontSize = 13.sp, fontFamily = FontFamily.Monospace)
    }
}
