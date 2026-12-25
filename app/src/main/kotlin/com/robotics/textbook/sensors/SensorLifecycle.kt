package com.robotics.textbook.sensors

import androidx.compose.runtime.Composable
import androidx.compose.runtime.DisposableEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.rememberUpdatedState
import androidx.compose.ui.platform.LocalLifecycleOwner
import androidx.lifecycle.Lifecycle
import androidx.lifecycle.LifecycleEventObserver

/**
 * Binds [sensorHub] to both the active UI tab ([enabled]) and the host Android lifecycle.
 * Unregisters high-rate IMU listeners immediately on ON_PAUSE and composition disposal,
 * invoking [onBeforeStart] prior to each start/resume so integrators reset stale timestamps.
 */
@Composable
fun BindSensorHubToLifecycle(
    sensorHub: ImuSensorHub,
    enabled: Boolean,
    onBeforeStart: () -> Unit = {}
) {
    val lifecycleOwner = LocalLifecycleOwner.current
    val latestOnBeforeStart by rememberUpdatedState(onBeforeStart)

    DisposableEffect(lifecycleOwner, sensorHub, enabled) {
        if (!enabled) {
            sensorHub.stop()
            return@DisposableEffect onDispose { sensorHub.stop() }
        }

        val observer = LifecycleEventObserver { _, event ->
            when (event) {
                Lifecycle.Event.ON_RESUME -> {
                    latestOnBeforeStart()
                    sensorHub.start()
                }
                Lifecycle.Event.ON_PAUSE -> {
                    sensorHub.stop()
                }
                else -> Unit
            }
        }

        lifecycleOwner.lifecycle.addObserver(observer)
        if (lifecycleOwner.lifecycle.currentState.isAtLeast(Lifecycle.State.RESUMED)) {
            latestOnBeforeStart()
            sensorHub.start()
        }

        onDispose {
            lifecycleOwner.lifecycle.removeObserver(observer)
            sensorHub.stop()
        }
    }
}
