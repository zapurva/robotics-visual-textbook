package com.robotics.textbook

import android.app.Application
import android.graphics.Color as AndroidColor
import android.os.Build
import android.os.Bundle
import androidx.activity.ComponentActivity
import androidx.activity.SystemBarStyle
import androidx.activity.compose.BackHandler
import androidx.activity.compose.setContent
import androidx.activity.enableEdgeToEdge
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableIntStateOf
import androidx.compose.runtime.saveable.rememberSaveable
import androidx.compose.runtime.setValue
import androidx.lifecycle.AndroidViewModel
import androidx.lifecycle.viewModelScope
import androidx.lifecycle.viewmodel.compose.viewModel
import com.robotics.textbook.diagnostics.DeviceCapabilitiesInspector
import com.robotics.textbook.diagnostics.DeviceCapabilitiesReport
import com.robotics.textbook.diagnostics.DiagnosticsScreen
import com.robotics.textbook.ui.chapters.Chapter1Screen
import com.robotics.textbook.ui.chapters.Chapter2Screen
import com.robotics.textbook.ui.chapters.Chapter3Screen
import com.robotics.textbook.ui.chapters.Chapter4Screen
import com.robotics.textbook.ui.chapters.Chapter5Screen
import com.robotics.textbook.ui.chapters.Chapter6Screen
import com.robotics.textbook.ui.chapters.Chapter7Screen
import com.robotics.textbook.ui.chapters.Chapter8Screen
import com.robotics.textbook.ui.chapters.Chapter9Screen
import com.robotics.textbook.ui.chapters.Chapter10Screen
import com.robotics.textbook.ui.home.HomeScreen
import com.robotics.textbook.ui.theme.RoboticsTextbookTheme
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.launch

private const val ROUTE_HOME = 0
private const val ROUTE_DIAGNOSTICS = -1

/**
 * Activity-scoped ViewModel that runs hardware/Camera2 capability inspection once
 * asynchronously off the Main Thread and caches the result across configuration changes.
 */
class MainViewModel(application: Application) : AndroidViewModel(application) {
    private val _capabilities = MutableStateFlow(
        DeviceCapabilitiesReport(
            deviceModel = "${Build.MANUFACTURER} ${Build.MODEL}",
            androidVersion = Build.VERSION.RELEASE ?: "?",
            apiLevel = Build.VERSION.SDK_INT,
            glesVersion = "Inspecting…",
            sensors = emptyList(),
            cameras = emptyList()
        )
    )
    val capabilities: StateFlow<DeviceCapabilitiesReport> = _capabilities.asStateFlow()

    init {
        viewModelScope.launch(Dispatchers.IO) {
            _capabilities.value = DeviceCapabilitiesInspector.inspect(getApplication())
        }
    }
}

class MainActivity : ComponentActivity() {

    override fun onCreate(savedInstanceState: Bundle?) {
        enableEdgeToEdge(
            statusBarStyle = SystemBarStyle.dark(AndroidColor.TRANSPARENT),
            navigationBarStyle = SystemBarStyle.dark(AndroidColor.TRANSPARENT)
        )
        super.onCreate(savedInstanceState)

        setContent {
            RoboticsTextbookTheme {
                val mainVm: MainViewModel = viewModel()
                val capabilities by mainVm.capabilities.collectAsState()
                var currentRoute by rememberSaveable { mutableIntStateOf(ROUTE_HOME) }

                BackHandler(enabled = currentRoute != ROUTE_HOME) {
                    currentRoute = ROUTE_HOME
                }

                when (currentRoute) {
                    ROUTE_HOME -> HomeScreen(
                        capabilities = capabilities,
                        onOpenChapter = { num -> currentRoute = num },
                        onOpenDiagnostics = { currentRoute = ROUTE_DIAGNOSTICS }
                    )

                    ROUTE_DIAGNOSTICS -> DiagnosticsScreen(
                        report = capabilities,
                        onBack = { currentRoute = ROUTE_HOME }
                    )

                    1 -> Chapter1Screen(onBack = { currentRoute = ROUTE_HOME })
                    2 -> Chapter2Screen(onBack = { currentRoute = ROUTE_HOME })
                    3 -> Chapter3Screen(onBack = { currentRoute = ROUTE_HOME })
                    4 -> Chapter4Screen(onBack = { currentRoute = ROUTE_HOME })
                    5 -> Chapter5Screen(onBack = { currentRoute = ROUTE_HOME })
                    6 -> Chapter6Screen(onBack = { currentRoute = ROUTE_HOME })
                    7 -> Chapter7Screen(onBack = { currentRoute = ROUTE_HOME })
                    8 -> Chapter8Screen(onBack = { currentRoute = ROUTE_HOME })
                    9 -> Chapter9Screen(onBack = { currentRoute = ROUTE_HOME })
                    10 -> Chapter10Screen(onBack = { currentRoute = ROUTE_HOME })
                    else -> HomeScreen(
                        capabilities = capabilities,
                        onOpenChapter = { num -> currentRoute = num },
                        onOpenDiagnostics = { currentRoute = ROUTE_DIAGNOSTICS }
                    )
                }
            }
        }
    }
}
