package com.carpilot.android.ui

import androidx.compose.foundation.Canvas
import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.WindowInsets
import androidx.compose.foundation.layout.fillMaxHeight
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.imePadding
import androidx.compose.foundation.layout.navigationBarsPadding
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.layout.statusBarsPadding
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.selection.selectable
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material3.HorizontalDivider
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Scaffold
import androidx.compose.material3.Surface
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.DisposableEffect
import androidx.compose.runtime.getValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.geometry.CornerRadius
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.geometry.Size
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.Path
import androidx.compose.ui.graphics.StrokeCap
import androidx.compose.ui.graphics.drawscope.Stroke
import androidx.compose.ui.semantics.Role
import androidx.compose.ui.semantics.contentDescription
import androidx.compose.ui.semantics.semantics
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.style.TextOverflow
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import androidx.lifecycle.Lifecycle
import androidx.lifecycle.LifecycleEventObserver
import androidx.lifecycle.compose.LocalLifecycleOwner
import androidx.lifecycle.compose.collectAsStateWithLifecycle
import androidx.lifecycle.viewmodel.compose.viewModel
import com.carpilot.android.AppTab
import com.carpilot.android.AppUiState
import com.carpilot.android.AppViewModel
import com.carpilot.android.LinkState
import com.carpilot.android.data.CameraState
import com.carpilot.android.ui.theme.Accent
import com.carpilot.android.ui.theme.AccentDeep
import com.carpilot.android.ui.theme.Amber
import com.carpilot.android.ui.theme.Danger
import com.carpilot.android.ui.theme.Good
import com.carpilot.android.ui.theme.Ink
import com.carpilot.android.ui.theme.InkDeep
import com.carpilot.android.ui.theme.OnAccent
import com.carpilot.android.ui.theme.PanelRaised
import com.carpilot.android.ui.theme.Stroke
import com.carpilot.android.ui.theme.TextMuted
import com.carpilot.android.ui.theme.TextPrimary
import com.carpilot.android.ui.theme.TextSecondary

/**
 * App shell: one persistent emergency stop and three tabs. The vehicle session is owned by
 * [AppViewModel]; leaving the foreground tears it down and sends a zero-velocity command.
 */
@Composable
fun CarPilotApp(viewModel: AppViewModel = viewModel()) {
    val state by viewModel.state.collectAsStateWithLifecycle()
    val lifecycleOwner = LocalLifecycleOwner.current

    DisposableEffect(lifecycleOwner) {
        val observer = LifecycleEventObserver { _, event ->
            when (event) {
                Lifecycle.Event.ON_START -> viewModel.onAppForegrounded()
                Lifecycle.Event.ON_STOP -> viewModel.onAppBackgrounded()
                else -> Unit
            }
        }
        lifecycleOwner.lifecycle.addObserver(observer)
        onDispose { lifecycleOwner.lifecycle.removeObserver(observer) }
    }

    Scaffold(
        modifier = Modifier
            .fillMaxSize()
            .background(Ink)
            .imePadding(),
        containerColor = Ink,
        contentWindowInsets = WindowInsets(0, 0, 0, 0),
        topBar = {
            CockpitTopBar(
                state = state,
                onEmergencyStop = viewModel::emergencyStop,
            )
        },
        bottomBar = {
            CockpitTabBar(
                selected = state.selectedTab,
                onSelect = viewModel::onTabSelected,
            )
        },
    ) { innerPadding ->
        Box(
            modifier = Modifier
                .fillMaxSize()
                .padding(innerPadding),
        ) {
            when (state.selectedTab) {
                AppTab.REMOTE -> RemoteScreen(
                    state = state,
                    onDrivePress = viewModel::pressDrive,
                    onDriveRelease = viewModel::releaseDrive,
                    onSpeedSelected = viewModel::setSpeed,
                    onServoPreset = { targets -> viewModel.sendServoPreset(targets) },
                    onOpenSettings = { viewModel.onTabSelected(AppTab.SETTINGS) },
                )
                AppTab.ASSISTANT -> AssistantScreen(
                    state = state,
                    onInputChange = viewModel::updateAiInput,
                    onSubmit = viewModel::submitAiCommand,
                    onToggleStep = viewModel::togglePlanStep,
                    onDiscardPlan = viewModel::discardPendingPlan,
                    onExecutePlan = viewModel::executeCheckedPlan,
                )
                AppTab.SETTINGS -> SettingsScreen(
                    state = state,
                    onVehicleSelect = viewModel::selectVehicle,
                    onHostChange = viewModel::updateHost,
                    onWsPortChange = viewModel::updateWsPort,
                    onCameraPortChange = viewModel::updateCameraPort,
                    onConnect = viewModel::connect,
                    onDisconnect = viewModel::disconnect,
                    onProviderChange = viewModel::updateAiProvider,
                    onBaseUrlChange = viewModel::updateAiBaseUrl,
                    onModelChange = viewModel::updateAiModel,
                    onApiKeyChange = viewModel::updateAiKey,
                    onAutoExecuteChange = viewModel::updateAiAutoExecute,
                )
            }
        }
    }
}

@Composable
private fun CockpitTopBar(
    state: AppUiState,
    onEmergencyStop: () -> Unit,
) {
    val (dotColor, statusText) = when (state.link) {
        LinkState.CONNECTED -> when (state.cameraState) {
            CameraState.Streaming -> Good to "车辆在线 · 画面正常"
            is CameraState.Retrying -> Amber to "车辆在线 · 画面重连中"
            CameraState.Connecting -> Amber to "车辆在线 · 画面连接中"
            CameraState.Idle -> TextSecondary to "车辆在线 · 无画面"
        }
        LinkState.CONNECTING -> Amber to "正在连接车辆…"
        LinkState.DISCONNECTED -> TextMuted to if (state.linkError != null) "连接失败 · 请查看设置" else "离线 · 等待连接"
    }
    Surface(color = InkDeep) {
        Column(modifier = Modifier.statusBarsPadding()) {
            Row(
                modifier = Modifier
                    .fillMaxWidth()
                    .height(58.dp)
                    .padding(horizontal = 13.dp),
                verticalAlignment = Alignment.CenterVertically,
            ) {
                BrandMark()
                Spacer(Modifier.width(9.dp))
                Column(modifier = Modifier.weight(1f)) {
                    Text(
                        text = "CARPILOT",
                        color = TextPrimary,
                        fontFamily = FontFamily.Monospace,
                        fontSize = 15.sp,
                        fontWeight = FontWeight.Bold,
                        letterSpacing = 1.5.sp,
                        maxLines = 1,
                    )
                    Spacer(Modifier.height(2.dp))
                    Row(verticalAlignment = Alignment.CenterVertically) {
                        Box(
                            modifier = Modifier
                                .size(6.dp)
                                .clip(RoundedCornerShape(50))
                                .background(dotColor),
                        )
                        Spacer(Modifier.width(5.dp))
                        Text(
                            text = statusText,
                            color = TextSecondary,
                            fontSize = 11.sp,
                            maxLines = 1,
                            overflow = TextOverflow.Ellipsis,
                        )
                    }
                }
                Spacer(Modifier.width(8.dp))
                ActiveVehicleBadge(state)
                Spacer(Modifier.width(6.dp))
                EmergencyStopButton(onClick = onEmergencyStop)
            }
            HorizontalDivider(color = Stroke, thickness = 1.dp)
        }
    }
}

@Composable
private fun ActiveVehicleBadge(state: AppUiState) {
    val name = state.vehicles.firstOrNull { it.id == state.selectedVehicleId }?.name ?: "未选择"
    val shape = RoundedCornerShape(50)
    Row(
        modifier = Modifier
            .clip(shape)
            .background(PanelRaised)
            .border(1.dp, Accent.copy(alpha = 0.5f), shape)
            .padding(horizontal = 9.dp, vertical = 5.dp)
            .semantics { contentDescription = "当前车辆：$name" },
        verticalAlignment = Alignment.CenterVertically,
    ) {
        Box(
            modifier = Modifier
                .size(5.dp)
                .clip(RoundedCornerShape(50))
                .background(Accent),
        )
        Spacer(Modifier.width(5.dp))
        Text(
            text = "当前 · $name",
            color = Accent,
            fontSize = 11.sp,
            fontWeight = FontWeight.Bold,
            maxLines = 1,
        )
    }
}

@Composable
private fun BrandMark() {
    Box(
        modifier = Modifier
            .size(34.dp)
            .clip(RoundedCornerShape(11.dp))
            .background(Accent),
        contentAlignment = Alignment.Center,
    ) {
        Canvas(modifier = Modifier.size(22.dp)) {
            val stroke = 2.dp.toPx()
            val w = size.width
            val h = size.height
            // Front silhouette: wide chassis with a raised sensor mast and drive wheels.
            val chassis = Path().apply {
                moveTo(w * 0.08f, h * 0.64f)
                lineTo(w * 0.20f, h * 0.43f)
                lineTo(w * 0.80f, h * 0.43f)
                lineTo(w * 0.92f, h * 0.64f)
                close()
            }
            drawPath(chassis, color = OnAccent, style = Stroke(width = stroke, join = androidx.compose.ui.graphics.StrokeJoin.Round))
            drawLine(OnAccent, Offset(w * 0.48f, h * 0.43f), Offset(w * 0.48f, h * 0.20f), stroke, cap = StrokeCap.Round)
            drawCircle(OnAccent, radius = stroke * 1.15f, center = Offset(w * 0.48f, h * 0.17f))
            drawCircle(OnAccent, radius = stroke * 0.95f, center = Offset(w * 0.24f, h * 0.78f))
            drawCircle(OnAccent, radius = stroke * 0.95f, center = Offset(w * 0.76f, h * 0.78f))
        }
    }
}

@Composable
private fun EmergencyStopButton(onClick: () -> Unit) {
    Surface(
        onClick = onClick,
        shape = RoundedCornerShape(12.dp),
        color = Danger,
        contentColor = InkDeep,
        modifier = Modifier
            .height(41.dp)
            .semantics { contentDescription = "急停：立即停止车辆、取消 AI 请求并清除待确认计划" },
    ) {
        Row(
            modifier = Modifier.padding(horizontal = 11.dp),
            verticalAlignment = Alignment.CenterVertically,
            horizontalArrangement = Arrangement.spacedBy(6.dp),
        ) {
            Box(
                modifier = Modifier
                    .size(8.dp)
                    .clip(RoundedCornerShape(2.dp))
                    .background(InkDeep),
            )
            Text(
                text = "急停",
                color = InkDeep,
                fontSize = 14.sp,
                fontWeight = FontWeight.ExtraBold,
                maxLines = 1,
            )
        }
    }
}

@Composable
private fun CockpitTabBar(
    selected: AppTab,
    onSelect: (AppTab) -> Unit,
) {
    Surface(color = InkDeep) {
        Column(modifier = Modifier.navigationBarsPadding()) {
            HorizontalDivider(color = Stroke, thickness = 1.dp)
            Row(
                modifier = Modifier
                    .fillMaxWidth()
                    .height(64.dp)
                    .padding(horizontal = 10.dp, vertical = 6.dp),
                horizontalArrangement = Arrangement.spacedBy(6.dp),
            ) {
                AppTab.entries.forEach { tab ->
                    val active = tab == selected
                    Column(
                        modifier = Modifier
                            .weight(1f)
                            .fillMaxHeight()
                            .clip(RoundedCornerShape(14.dp))
                            .background(if (active) AccentDeep.copy(alpha = 0.55f) else Color.Transparent)
                            .selectable(
                                selected = active,
                                onClick = { onSelect(tab) },
                                role = Role.Tab,
                            ),
                        verticalArrangement = Arrangement.Center,
                        horizontalAlignment = Alignment.CenterHorizontally,
                    ) {
                        TabGlyph(tab = tab, active = active)
                        Spacer(Modifier.height(3.dp))
                        Text(
                            text = tab.label,
                            color = if (active) Accent else TextSecondary,
                            fontSize = 11.sp,
                            fontWeight = if (active) FontWeight.Bold else FontWeight.Medium,
                            maxLines = 1,
                        )
                    }
                }
            }
        }
    }
}

@Composable
private fun TabGlyph(tab: AppTab, active: Boolean) {
    val color = if (active) Accent else TextSecondary
    Canvas(modifier = Modifier.size(19.dp)) {
        val w = size.width
        val h = size.height
        val stroke = 1.55.dp.toPx()
        when (tab) {
            AppTab.REMOTE -> {
                // Gamepad silhouette, a D-pad, and two action dots.
                drawRoundRect(
                    color = color,
                    topLeft = Offset(w * 0.04f, h * 0.25f),
                    size = Size(w * 0.92f, h * 0.54f),
                    cornerRadius = CornerRadius(w * 0.26f, w * 0.26f),
                    style = Stroke(width = stroke),
                )
                val c = Offset(w * 0.30f, h * 0.52f)
                val r = w * 0.075f
                drawLine(color, c.copy(x = c.x - r), c.copy(x = c.x + r), stroke, cap = StrokeCap.Round)
                drawLine(color, c.copy(y = c.y - r), c.copy(y = c.y + r), stroke, cap = StrokeCap.Round)
                drawCircle(color, radius = stroke * 0.86f, center = Offset(w * 0.69f, h * 0.43f))
                drawCircle(color, radius = stroke * 0.86f, center = Offset(w * 0.80f, h * 0.59f))
            }
            AppTab.ASSISTANT -> {
                // Four-point sparkle beside a small orbit dot: an assistant, not a chat timer.
                val cx = w * 0.44f
                val cy = h * 0.46f
                val outer = w * 0.38f
                val inner = w * 0.12f
                val sparkle = Path().apply {
                    moveTo(cx, cy - outer)
                    lineTo(cx + inner, cy - inner)
                    lineTo(cx + outer, cy)
                    lineTo(cx + inner, cy + inner)
                    lineTo(cx, cy + outer)
                    lineTo(cx - inner, cy + inner)
                    lineTo(cx - outer, cy)
                    lineTo(cx - inner, cy - inner)
                    close()
                }
                drawPath(sparkle, color = color, style = Stroke(width = stroke, join = androidx.compose.ui.graphics.StrokeJoin.Round))
                drawCircle(color, radius = stroke * 0.85f, center = Offset(w * 0.85f, h * 0.18f))
            }
            AppTab.SETTINGS -> {
                // Three sliders with knobs at different positions.
                val xs = listOf(0.16f, 0.55f, 0.82f)
                listOf(0.27f, 0.73f, 0.42f).forEachIndexed { index, yFraction ->
                    val y = h * yFraction
                    drawLine(color, Offset(w * 0.08f, y), Offset(w * 0.92f, y), stroke, cap = StrokeCap.Round)
                    drawCircle(
                        color = if (active) InkDeep else TextSecondary,
                        radius = w * 0.13f,
                        center = Offset(w * xs[index], y),
                    )
                    drawCircle(
                        color = color,
                        radius = w * 0.13f,
                        center = Offset(w * xs[index], y),
                        style = Stroke(width = stroke),
                    )
                }
            }
        }
    }
}
