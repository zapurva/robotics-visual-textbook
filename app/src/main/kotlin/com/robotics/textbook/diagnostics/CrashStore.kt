package com.robotics.textbook.diagnostics

import android.content.Context
import android.content.SharedPreferences
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import java.io.PrintWriter
import java.io.StringWriter
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale

data class DiagnosticLogEntry(
    val timestamp: String,
    val level: String,
    val tag: String,
    val message: String
)

/**
 * In-app crash and runtime log store designed for phone-only debugging without a PC/logcat.
 * Persists the last uncaught exception across app restarts in SharedPreferences.
 */
object CrashStore {
    private const val PREFS_NAME = "robotics_textbook_diagnostics"
    private const val KEY_LAST_CRASH = "last_crash_trace"
    private const val KEY_LAST_CRASH_TIME = "last_crash_time"
    private const val MAX_LOGS = 200

    private var prefs: SharedPreferences? = null
    private val dateFormat = SimpleDateFormat("HH:mm:ss.SSS", Locale.US)

    private val _logs = MutableStateFlow<List<DiagnosticLogEntry>>(emptyList())
    val logs: StateFlow<List<DiagnosticLogEntry>> = _logs.asStateFlow()

    private val _lastCrash = MutableStateFlow<String?>(null)
    val lastCrash: StateFlow<String?> = _lastCrash.asStateFlow()

    private val _lastCrashTime = MutableStateFlow<String?>(null)
    val lastCrashTime: StateFlow<String?> = _lastCrashTime.asStateFlow()

    fun init(context: Context) {
        val sp = context.applicationContext.getSharedPreferences(PREFS_NAME, Context.MODE_PRIVATE)
        prefs = sp
        _lastCrash.value = sp.getString(KEY_LAST_CRASH, null)
        _lastCrashTime.value = sp.getString(KEY_LAST_CRASH_TIME, null)
        logInfo("App", "Diagnostics initialized")
    }

    fun installUncaughtExceptionHandler() {
        val previous = Thread.getDefaultUncaughtExceptionHandler()
        Thread.setDefaultUncaughtExceptionHandler { thread, throwable ->
            recordCrash(thread.name, throwable)
            previous?.uncaughtException(thread, throwable)
        }
    }

    fun recordCrash(threadName: String, throwable: Throwable) {
        val sw = StringWriter()
        val pw = PrintWriter(sw)
        pw.println("Thread: $threadName")
        throwable.printStackTrace(pw)
        val trace = sw.toString()
        val time = SimpleDateFormat("yyyy-MM-dd HH:mm:ss", Locale.US).format(Date())

        prefs?.edit()
            ?.putString(KEY_LAST_CRASH, trace)
            ?.putString(KEY_LAST_CRASH_TIME, time)
            ?.commit() // synchronous commit before process exits

        _lastCrash.value = trace
        _lastCrashTime.value = time
        logError("CRASH", trace.take(300))
    }

    fun clearLastCrash() {
        prefs?.edit()
            ?.remove(KEY_LAST_CRASH)
            ?.remove(KEY_LAST_CRASH_TIME)
            ?.apply()
        _lastCrash.value = null
        _lastCrashTime.value = null
    }

    fun logInfo(tag: String, message: String) = append("INFO", tag, message)

    fun logWarn(tag: String, message: String) = append("WARN", tag, message)

    fun logError(tag: String, message: String) = append("ERROR", tag, message)

    private fun append(level: String, tag: String, message: String) {
        val entry = DiagnosticLogEntry(
            timestamp = synchronized(dateFormat) { dateFormat.format(Date()) },
            level = level,
            tag = tag,
            message = message
        )
        synchronized(this) {
            val updated = (_logs.value + entry).takeLast(MAX_LOGS)
            _logs.value = updated
        }
    }

    fun exportAllText(capabilitiesSummary: String): String = buildString {
        appendLine("=== Robotics Visual Textbook Diagnostics ===")
        appendLine(capabilitiesSummary)
        appendLine()
        val crash = _lastCrash.value
        if (crash != null) {
            appendLine("=== Last Crash (${_lastCrashTime.value ?: "unknown"}) ===")
            appendLine(crash)
            appendLine()
        }
        appendLine("=== Recent Logs ===")
        for (entry in _logs.value) {
            appendLine("${entry.timestamp} [${entry.level}/${entry.tag}] ${entry.message}")
        }
    }
}
