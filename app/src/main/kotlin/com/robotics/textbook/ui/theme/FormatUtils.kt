package com.robotics.textbook.ui.theme

import java.util.Locale

/**
 * Locale-invariant numeric formatting helper (`Locale.US`) so matrices, tuples, and
 * technical metrics always render with `.` decimal separators and pass Android Lint `DefaultLocale`.
 */
fun fmt(pattern: String, vararg args: Any?): String = String.format(Locale.US, pattern, *args)
