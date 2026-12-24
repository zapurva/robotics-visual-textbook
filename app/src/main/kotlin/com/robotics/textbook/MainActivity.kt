package com.robotics.textbook

import android.os.Bundle
import androidx.activity.ComponentActivity
import androidx.activity.compose.BackHandler
import androidx.activity.compose.setContent
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import com.robotics.textbook.diagnostics.DeviceCapabilitiesInspector
import com.robotics.textbook.diagnostics.DiagnosticsScreen
import com.robotics.textbook.ui.chapters.Chapter1Screen
import com.robotics.textbook.ui.chapters.Chapter2Screen
import com.robotics.textbook.ui.chapters.Chapter3Screen
import com.robotics.textbook.ui.chapters.Chapter4Screen
import com.robotics.textbook.ui.chapters.Chapter5Screen
import com.robotics.textbook.ui.home.HomeScreen
import com.robotics.textbook.ui.theme.RoboticsTextbookTheme

private sealed interface Screen {
    data object Home : Screen
    data object Diagnostics : Screen
    data class Chapter(val number: Int) : Screen
}

class MainActivity : ComponentActivity() {

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)

        val capabilities = DeviceCapabilitiesInspector.inspect(this)

        setContent {
            RoboticsTextbookTheme {
                var currentScreen by remember { mutableStateOf<Screen>(Screen.Home) }

                BackHandler(enabled = currentScreen != Screen.Home) {
                    currentScreen = Screen.Home
                }

                when (val screen = currentScreen) {
                    Screen.Home -> HomeScreen(
                        capabilities = capabilities,
                        onOpenChapter = { num -> currentScreen = Screen.Chapter(num) },
                        onOpenDiagnostics = { currentScreen = Screen.Diagnostics }
                    )

                    Screen.Diagnostics -> DiagnosticsScreen(
                        report = capabilities,
                        onBack = { currentScreen = Screen.Home }
                    )

                    is Screen.Chapter -> when (screen.number) {
                        1 -> Chapter1Screen(onBack = { currentScreen = Screen.Home })
                        2 -> Chapter2Screen(onBack = { currentScreen = Screen.Home })
                        3 -> Chapter3Screen(onBack = { currentScreen = Screen.Home })
                        4 -> Chapter4Screen(onBack = { currentScreen = Screen.Home })
                        5 -> Chapter5Screen(onBack = { currentScreen = Screen.Home })
                        else -> HomeScreen(
                            capabilities = capabilities,
                            onOpenChapter = { num -> currentScreen = Screen.Chapter(num) },
                            onOpenDiagnostics = { currentScreen = Screen.Diagnostics }
                        )
                    }
                }
            }
        }
    }
}
