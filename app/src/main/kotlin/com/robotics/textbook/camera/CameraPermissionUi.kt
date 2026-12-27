package com.robotics.textbook.camera

import android.Manifest
import android.app.Activity
import android.content.Context
import android.content.ContextWrapper
import android.content.Intent
import android.content.pm.PackageManager
import android.net.Uri
import android.provider.Settings
import androidx.activity.compose.rememberLauncherForActivityResult
import androidx.activity.result.contract.ActivityResultContracts
import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.defaultMinSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material3.Button
import androidx.compose.material3.ButtonDefaults
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.DisposableEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.saveable.rememberSaveable
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import androidx.core.app.ActivityCompat
import androidx.core.content.ContextCompat
import androidx.lifecycle.Lifecycle
import androidx.lifecycle.LifecycleEventObserver
import androidx.lifecycle.compose.LocalLifecycleOwner
import com.robotics.textbook.ui.theme.LabColors

data class CameraPermissionState(
    val hasPermission: Boolean,
    val permanentlyDenied: Boolean,
    val requestPermission: () -> Unit,
    val openAppSettings: () -> Unit
)

private tailrec fun Context.findActivity(): Activity? = when (this) {
    is Activity -> this
    is ContextWrapper -> baseContext.findActivity()
    else -> null
}

/**
 * Tracks [Manifest.permission.CAMERA] with automatic [Lifecycle.Event.ON_RESUME] re-checking
 * (so returning from Android App Settings unlocks Camera2 labs immediately) and detects
 * permanent denial to offer an "Open App Settings" fallback.
 */
@Composable
fun rememberCameraPermissionState(): CameraPermissionState {
    val context = LocalContext.current
    val lifecycleOwner = LocalLifecycleOwner.current

    fun checkGranted(): Boolean =
        ContextCompat.checkSelfPermission(context, Manifest.permission.CAMERA) ==
            PackageManager.PERMISSION_GRANTED

    var hasPermission by rememberSaveable { mutableStateOf(checkGranted()) }
    var hasRequested by rememberSaveable { mutableStateOf(false) }
    var permanentlyDenied by rememberSaveable { mutableStateOf(false) }

    val launcher = rememberLauncherForActivityResult(
        contract = ActivityResultContracts.RequestPermission()
    ) { granted ->
        hasRequested = true
        hasPermission = granted
        if (granted) {
            permanentlyDenied = false
        } else {
            val activity = context.findActivity()
            permanentlyDenied = activity != null &&
                !ActivityCompat.shouldShowRequestPermissionRationale(activity, Manifest.permission.CAMERA)
        }
    }

    DisposableEffect(lifecycleOwner, context) {
        val observer = LifecycleEventObserver { _, event ->
            if (event == Lifecycle.Event.ON_RESUME) {
                val granted = checkGranted()
                hasPermission = granted
                if (granted) {
                    permanentlyDenied = false
                } else if (hasRequested) {
                    val activity = context.findActivity()
                    if (activity != null &&
                        !ActivityCompat.shouldShowRequestPermissionRationale(activity, Manifest.permission.CAMERA)
                    ) {
                        permanentlyDenied = true
                    }
                }
            }
        }
        lifecycleOwner.lifecycle.addObserver(observer)
        onDispose { lifecycleOwner.lifecycle.removeObserver(observer) }
    }

    val openSettings = {
        val intent = Intent(
            Settings.ACTION_APPLICATION_DETAILS_SETTINGS,
            Uri.fromParts("package", context.packageName, null)
        ).apply {
            addFlags(Intent.FLAG_ACTIVITY_NEW_TASK)
        }
        context.startActivity(intent)
    }

    return CameraPermissionState(
        hasPermission = hasPermission,
        permanentlyDenied = permanentlyDenied,
        requestPermission = {
            if (permanentlyDenied) {
                openSettings()
            } else {
                launcher.launch(Manifest.permission.CAMERA)
            }
        },
        openAppSettings = openSettings
    )
}

@Composable
fun CameraPermissionPromptCard(
    description: String,
    permissionState: CameraPermissionState,
    modifier: Modifier = Modifier
) {
    Column(
        modifier = modifier
            .fillMaxWidth()
            .background(LabColors.Surface, RoundedCornerShape(16.dp))
            .border(1.dp, LabColors.Border, RoundedCornerShape(16.dp))
            .padding(20.dp),
        verticalArrangement = Arrangement.spacedBy(10.dp),
        horizontalAlignment = Alignment.CenterHorizontally
    ) {
        Text(
            text = if (permissionState.permanentlyDenied) "Camera Permission Disabled" else "Camera2 Permission Needed",
            color = LabColors.TextPrimary,
            fontSize = 16.sp,
            fontWeight = FontWeight.Bold
        )
        Text(
            text = if (permissionState.permanentlyDenied) {
                "$description\n\nCamera access was permanently denied. Open App Settings → Permissions → Camera to enable it."
            } else {
                description
            },
            color = LabColors.TextSecondary,
            fontSize = 13.sp,
            lineHeight = 19.sp
        )
        Button(
            onClick = if (permissionState.permanentlyDenied) {
                permissionState.openAppSettings
            } else {
                permissionState.requestPermission
            },
            modifier = Modifier.defaultMinSize(minHeight = 48.dp),
            shape = RoundedCornerShape(10.dp),
            colors = ButtonDefaults.buttonColors(
                containerColor = LabColors.Accent,
                contentColor = LabColors.Background
            )
        ) {
            Text(
                text = if (permissionState.permanentlyDenied) "Open App Settings" else "Enable Camera2",
                fontWeight = FontWeight.Bold
            )
        }
    }
}
