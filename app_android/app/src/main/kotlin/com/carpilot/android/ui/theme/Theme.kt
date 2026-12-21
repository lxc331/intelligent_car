package com.carpilot.android.ui.theme

import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.darkColorScheme
import androidx.compose.runtime.Composable
import androidx.compose.ui.graphics.Color

private val ColorOnError = Color(0xFF2B060B)

private val CockpitColors = darkColorScheme(
    primary = Accent,
    onPrimary = OnAccent,
    primaryContainer = AccentDeep,
    onPrimaryContainer = Accent,
    secondary = Sky,
    onSecondary = InkDeep,
    secondaryContainer = PanelRaised,
    onSecondaryContainer = TextPrimary,
    tertiary = Amber,
    onTertiary = InkDeep,
    background = Ink,
    onBackground = TextPrimary,
    surface = Panel,
    onSurface = TextPrimary,
    surfaceVariant = PanelRaised,
    onSurfaceVariant = TextSecondary,
    outline = Stroke,
    outlineVariant = Stroke,
    error = Danger,
    onError = ColorOnError,
    errorContainer = DangerDeep,
    onErrorContainer = Danger,
    scrim = InkDeep,
    surfaceContainerLowest = InkDeep,
    surfaceContainerLow = Panel,
    surfaceContainer = Panel,
    surfaceContainerHigh = PanelRaised,
    surfaceContainerHighest = PanelBright,
)

/** Always dark: a light theme would hurt camera visibility in the field. */
@Composable
fun CarPilotTheme(content: @Composable () -> Unit) {
    MaterialTheme(
        colorScheme = CockpitColors,
        typography = Typography,
        content = content,
    )
}
