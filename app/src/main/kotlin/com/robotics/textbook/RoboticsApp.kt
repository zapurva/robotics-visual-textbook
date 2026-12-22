package com.robotics.textbook

import android.app.Application
import com.robotics.textbook.diagnostics.CrashStore

class RoboticsApp : Application() {
    override fun onCreate() {
        super.onCreate()
        CrashStore.init(this)
        CrashStore.installUncaughtExceptionHandler()
    }
}
