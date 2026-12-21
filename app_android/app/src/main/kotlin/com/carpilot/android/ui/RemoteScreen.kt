package com.carpilot.android.ui

import androidx.compose.foundation.BorderStroke
import androidx.compose.foundation.Canvas
import androidx.compose.foundation.Image
import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.clickable
import androidx.compose.foundation.gestures.awaitEachGesture
import androidx.compose.foundation.gestures.awaitFirstDown
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.BoxScope
import androidx.compose.foundation.layout.BoxWithConstraints
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.ExperimentalLayoutApi
import androidx.compose.foundation.layout.FlowRow
import androidx.compose.foundation.layout.PaddingValues
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.aspectRatio
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.lazy.LazyColumn
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.shape.CircleShape
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.getValue
import androidx.compose.runtime.rememberUpdatedState
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.alpha
import androidx.compose.ui.draw.clip
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.graphics.Brush
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.drawscope.Stroke
import androidx.compose.ui.input.pointer.pointerInput
import androidx.compose.ui.layout.ContentScale
import androidx.compose.ui.semantics.Role
import androidx.compose.ui.semantics.contentDescription
import androidx.compose.ui.semantics.role
import androidx.compose.ui.semantics.semantics
import androidx.compose.ui.semantics.stateDescription
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.style.TextAlign
import androidx.compose.ui.text.style.TextOverflow
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import com.carpilot.android.AppUiState
import com.carpilot.android.LinkState
import com.carpilot.android.core.DriveKey
import com.carpilot.android.core.DriveMath
import com.carpilot.android.core.DriveSpeed
import com.carpilot.android.core.Joint
import com.carpilot.android.data.CameraState
import com.carpilot.android.ui.components.CockpitButton
import com.carpilot.android.ui.components.CockpitPanel
import com.carpilot.android.ui.components.SectionHeader
import com.carpilot.android.ui.components.StatusPill
import com.carpilot.android.ui.theme.Accent
import com.carpilot.android.ui.theme.Amber
import com.carpilot.android.ui.theme.AmberDeep
import com.carpilot.android.ui.theme.Danger
import com.carpilot.android.ui.theme.Good
import com.carpilot.android.ui.theme.Ink
import com.carpilot.android.ui.theme.InkDeep
import com.carpilot.android.ui.theme.OnAccent
import com.carpilot.android.ui.theme.Panel
import com.carpilot.android.ui.theme.PanelRaised
import com.carpilot.android.ui.theme.Stroke
import com.carpilot.android.ui.theme.StrokeBright
import com.carpilot.android.ui.theme.TextMuted
import com.carpilot.android.ui.theme.TextPrimary
import com.carpilot.android.ui.theme.TextSecondary
import java.util.Locale

private data class ServoPreset(val label: String, val detail: String, val targets: Map<Joint, Int>)

// Reference car #1 defaults. They are intentionally visible as "presets", not hidden or
// billed as universal: servo calibration differs between cars.
private val SERVO_PRESETS = listOf(
    ServoPreset("前视", "俯仰 1500", mapOf(Joint.PITCH to 1500)),
    ServoPreset("俯视", "俯仰 1300", mapOf(Joint.PITCH to 1300)),
    ServoPreset("夹爪张开", "夹爪 2000", mapOf(Joint.GRIPPER to 2000)),
    ServoPreset("夹爪夹紧", "夹爪 1500", mapOf(Joint.GRIPPER to 1500)),
    ServoPreset("升降臂抬起", "升降臂 1200", mapOf(Joint.ARM to 1200)),
    ServoPreset("升降臂降下", "升降臂 1700", mapOf(Joint.ARM to 1700)),
)

@Composable
fun RemoteScreen(
    state: AppUiState,
    onDrivePress: (DriveKey) -> Unit,
    onDriveRelease: (DriveKey) -> Unit,
    onSpeedSelected: (DriveSpeed) -> Unit,
    onServoPreset: (Map<Joint, Int>) -> Unit,
    onOpenSettings: () -> Unit,
) {
    val notice = state.commandNotice ?: (state.cameraState as? CameraState.Retrying)?.message?.let {
        "画面重连中：$it"
    }
    BoxWithConstraints(modifier = Modifier.fillMaxSize()) {
        if (maxWidth >= 720.dp) {
            Row(
                modifier = Modifier.fillMaxSize().padding(horizontal = 20.dp, vertical = 8.dp),
                horizontalArrangement = Arrangement.spacedBy(14.dp),
            ) {
                Column(
                    modifier = Modifier.weight(1.08f),
                    verticalArrangement = Arrangement.spacedBy(10.dp),
                ) {
                    CameraCard(state = state, onOpenSettings = onOpenSettings)
                    if (notice != null) NoticeBanner(notice)
                }
                Column(
                    modifier = Modifier.weight(0.92f).verticalScroll(rememberScrollState()),
                    verticalArrangement = Arrangement.spacedBy(10.dp),
                ) {
                    DrivePanel(
                        state = state,
                        onDrivePress = onDrivePress,
                        onDriveRelease = onDriveRelease,
                        onSpeedSelected = onSpeedSelected,
                    )
                    ServoShelf(
                        enabled = state.link == LinkState.CONNECTED && !state.aiExecuting,
                        onServoPreset = onServoPreset,
                    )
                    Spacer(Modifier.height(4.dp))
                }
            }
        } else {
            LazyColumn(
                modifier = Modifier.fillMaxSize(),
                contentPadding = PaddingValues(horizontal = 14.dp, vertical = 8.dp),
                verticalArrangement = Arrangement.spacedBy(10.dp),
            ) {
                item(key = "camera") { CameraCard(state = state, onOpenSettings = onOpenSettings) }
                if (notice != null) {
                    item(key = "notice") { NoticeBanner(notice) }
                }
                item(key = "drive") {
                    DrivePanel(
                        state = state,
                        onDrivePress = onDrivePress,
                        onDriveRelease = onDriveRelease,
                        onSpeedSelected = onSpeedSelected,
                    )
                }
                item(key = "servo") {
                    ServoShelf(
                        enabled = state.link == LinkState.CONNECTED && !state.aiExecuting,
                        onServoPreset = onServoPreset,
                    )
                }
                item(key = "end") { Spacer(Modifier.height(4.dp)) }
            }
        }
    }
}

@Composable
private fun CameraCard(state: AppUiState, onOpenSettings: () -> Unit) {
    val shape = RoundedCornerShape(20.dp)
    val frame = state.cameraFrame
    val streaming = frame != null && state.cameraState is CameraState.Streaming
    val (camLabel, camColor) = when {
        streaming -> "LIVE" to Good
        state.cameraState is CameraState.Retrying -> "RECONNECT" to Amber
        state.cameraState is CameraState.Connecting || state.cameraState is CameraState.Streaming -> "LINKING" to Amber
        else -> "OFFLINE" to TextMuted
    }
    Box(
        modifier = Modifier
            .fillMaxWidth()
            .aspectRatio(16f / 9f)
            .clip(shape)
            .background(InkDeep)
            .border(1.dp, if (streaming) StrokeBright else Stroke, shape),
    ) {
        if (frame != null) {
            Image(
                bitmap = frame,
                contentDescription = "小车摄像头实时画面",
                contentScale = ContentScale.Fit,
                modifier = Modifier.fillMaxSize(),
            )
        } else {
            CameraPlaceholder(state = state, onOpenSettings = onOpenSettings)
        }

        Row(
            modifier = Modifier
                .align(Alignment.TopCenter)
                .fillMaxWidth()
                .background(Brush.verticalGradient(listOf(InkDeep.copy(alpha = 0.72f), Color.Transparent)))
                .padding(horizontal = 10.dp, vertical = 9.dp),
            verticalAlignment = Alignment.CenterVertically,
        ) {
            StatusPill(text = camLabel, color = camColor)
            Spacer(Modifier.weight(1f))
            Text(
                text = "CAM :${state.cameraPort}",
                color = TextPrimary.copy(alpha = 0.72f),
                fontFamily = FontFamily.Monospace,
                fontSize = 10.sp,
                letterSpacing = 0.8.sp,
            )
        }

        if (!streaming) {
            // A stale retry frame stays visible, with an explicit overlay so it is never
            // mistaken for a live view.
            if (frame != null) {
                Box(
                    modifier = Modifier.align(Alignment.Center).clip(RoundedCornerShape(10.dp))
                        .background(InkDeep.copy(alpha = 0.80f)).padding(horizontal = 10.dp, vertical = 6.dp),
                ) {
                    Text("画面暂不可用 · 正在重连", color = Amber, style = MaterialTheme.typography.labelMedium)
                }
            }
        }

        Row(
            modifier = Modifier
                .align(Alignment.BottomCenter)
                .fillMaxWidth()
                .background(Brush.verticalGradient(listOf(Color.Transparent, InkDeep.copy(alpha = 0.92f))))
                .padding(start = 12.dp, end = 12.dp, top = 18.dp, bottom = 8.dp),
            verticalAlignment = Alignment.CenterVertically,
        ) {
            val batteryLabel = when {
                state.batteryPercent != null && state.batteryVoltage != null ->
                    "电量 ${state.batteryPercent}% · ${format(state.batteryVoltage, 2)} V"
                state.batteryPercent != null -> "电量 ${state.batteryPercent}%"
                state.batteryVoltage != null -> "电池 ${format(state.batteryVoltage, 2)} V"
                else -> "电量 --"
            }
            val batteryColor = when {
                state.batteryPercent != null -> Good
                state.batteryVoltage != null -> when {
                    state.batteryVoltage >= 7.0 -> Good
                    state.batteryVoltage >= 6.6 -> Amber
                    else -> Danger
                }
                else -> TextSecondary
            }
            val x = state.pose?.let { format(it.x, 2) } ?: "--"
            val y = state.pose?.let { format(it.y, 2) } ?: "--"
            val yaw = state.pose?.let { "${format(it.yawDegrees, 0)}°" } ?: "--°"
            Text(
                text = batteryLabel,
                color = batteryColor,
                fontFamily = FontFamily.Monospace,
                fontSize = 10.sp,
                maxLines = 1,
            )
            Spacer(Modifier.weight(1f))
            Text(
                text = "x $x  y $y  ·  $yaw",
                color = if (state.pose != null) TextPrimary else TextSecondary,
                fontFamily = FontFamily.Monospace,
                fontSize = 10.sp,
                maxLines = 1,
            )
        }
    }
}

@Composable
private fun BoxScope.CameraPlaceholder(state: AppUiState, onOpenSettings: () -> Unit) {
    Canvas(modifier = Modifier.matchParentSize()) {
        val step = 42.dp.toPx()
        val line = Color(0xFF17303C)
        var x = step
        while (x < size.width) {
            drawLine(line, Offset(x, 0f), Offset(x, size.height), strokeWidth = 1f)
            x += step
        }
        var y = step
        while (y < size.height) {
            drawLine(line, Offset(0f, y), Offset(size.width, y), strokeWidth = 1f)
            y += step
        }
        // Corner brackets, like a viewfinder that has not locked onto a feed yet.
        val inset = 18.dp.toPx()
        val arm = 18.dp.toPx()
        val bracket = Color(0xFF3B6674)
        val stroke = 2.dp.toPx()
        drawLine(bracket, Offset(inset, inset + arm), Offset(inset, inset), strokeWidth = stroke)
        drawLine(bracket, Offset(inset, inset), Offset(inset + arm, inset), strokeWidth = stroke)
        drawLine(bracket, Offset(size.width - inset - arm, inset), Offset(size.width - inset, inset), strokeWidth = stroke)
        drawLine(bracket, Offset(size.width - inset, inset), Offset(size.width - inset, inset + arm), strokeWidth = stroke)
        drawCircle(Accent.copy(alpha = 0.20f), radius = 28.dp.toPx(), center = center, style = Stroke(1.5.dp.toPx()))
        drawCircle(Accent.copy(alpha = 0.45f), radius = 5.dp.toPx(), center = center)
    }
    val (title, subtitle) = when {
        state.link == LinkState.CONNECTING -> "正在连接车辆…" to "等待实时数据与摄像头"
        state.link == LinkState.CONNECTED && state.cameraState is CameraState.Retrying -> "摄像头重连中…" to "底盘仍可手动驾驶，请确认周围环境"
        state.link == LinkState.CONNECTED -> "等待实时画面…" to "AI 执行前必须有可用画面"
        else -> "车辆离线 · 画面未接入" to "先在设置中连接车辆与摄像头"
    }
    Column(
        modifier = Modifier.fillMaxSize().padding(horizontal = 24.dp),
        verticalArrangement = Arrangement.Center,
        horizontalAlignment = Alignment.CenterHorizontally,
    ) {
        Text(
            text = "▣",
            color = Accent.copy(alpha = 0.72f),
            fontSize = 28.sp,
            lineHeight = 32.sp,
        )
        Spacer(Modifier.height(4.dp))
        Text(text = title, style = MaterialTheme.typography.titleMedium, color = TextPrimary, textAlign = TextAlign.Center)
        Text(text = subtitle, style = MaterialTheme.typography.bodySmall, color = TextSecondary, textAlign = TextAlign.Center)
        if (state.link == LinkState.DISCONNECTED) {
            Spacer(Modifier.height(10.dp))
            CockpitButton(
                text = "配置连接",
                onClick = onOpenSettings,
                tone = com.carpilot.android.ui.components.ActionTone.SECONDARY,
            )
        }
    }
}

@Composable
private fun NoticeBanner(text: String) {
    Row(
        modifier = Modifier
            .fillMaxWidth()
            .clip(RoundedCornerShape(13.dp))
            .background(AmberDeep.copy(alpha = 0.82f))
            .border(1.dp, Amber.copy(alpha = 0.40f), RoundedCornerShape(13.dp))
            .padding(horizontal = 11.dp, vertical = 9.dp),
        verticalAlignment = Alignment.Top,
    ) {
        Box(
            modifier = Modifier.size(18.dp).clip(CircleShape).background(Amber.copy(alpha = 0.18f)),
            contentAlignment = Alignment.Center,
        ) {
            Text("!", color = Amber, fontWeight = FontWeight.Bold, fontSize = 12.sp)
        }
        Spacer(Modifier.width(8.dp))
        Text(
            text = text,
            color = Color(0xFFFFD9A3),
            style = MaterialTheme.typography.bodySmall,
            modifier = Modifier.weight(1f),
        )
    }
}

@Composable
private fun DrivePanel(
    state: AppUiState,
    onDrivePress: (DriveKey) -> Unit,
    onDriveRelease: (DriveKey) -> Unit,
    onSpeedSelected: (DriveSpeed) -> Unit,
) {
    val lockedByAi = state.aiExecuting
    val connected = state.link == LinkState.CONNECTED
    val enabled = connected && !lockedByAi
    CockpitPanel(modifier = Modifier.fillMaxWidth(), padding = PaddingValues(12.dp)) {
        SectionHeader(
            index = "01",
            title = "底盘驾驶",
            hint = when {
                lockedByAi -> "AI 执行中 · 手动已锁定"
                connected -> "按住行驶 · 松开即停"
                else -> "连接车辆后可驾驶"
            },
        )
        Spacer(Modifier.height(9.dp))
        Row(
            modifier = Modifier.fillMaxWidth(),
            verticalAlignment = Alignment.CenterVertically,
        ) {
            DrivePad(
                modifier = Modifier.weight(1.08f).alpha(if (enabled) 1f else 0.42f),
                activeKeys = state.activeKeys,
                enabled = enabled,
                onDrivePress = onDrivePress,
                onDriveRelease = onDriveRelease,
            )
            Spacer(Modifier.width(10.dp))
            Column(modifier = Modifier.weight(0.92f)) {
                Row(
                    modifier = Modifier.fillMaxWidth().alpha(if (enabled) 1f else 0.42f),
                    horizontalArrangement = Arrangement.spacedBy(6.dp),
                ) {
                    HoldKey(
                        label = "↶",
                        caption = "左转",
                        key = DriveKey.TURN_LEFT,
                        active = DriveKey.TURN_LEFT in state.activeKeys,
                        enabled = enabled,
                        onPress = onDrivePress,
                        onRelease = onDriveRelease,
                        modifier = Modifier.weight(1f).height(54.dp),
                    )
                    HoldKey(
                        label = "↷",
                        caption = "右转",
                        key = DriveKey.TURN_RIGHT,
                        active = DriveKey.TURN_RIGHT in state.activeKeys,
                        enabled = enabled,
                        onPress = onDrivePress,
                        onRelease = onDriveRelease,
                        modifier = Modifier.weight(1f).height(54.dp),
                    )
                }
                Spacer(Modifier.height(9.dp))
                Text(
                    text = "速度档 / m·s⁻¹",
                    style = MaterialTheme.typography.labelSmall,
                    color = TextSecondary,
                    maxLines = 1,
                )
                Spacer(Modifier.height(4.dp))
                Row(
                    modifier = Modifier.fillMaxWidth(),
                    horizontalArrangement = Arrangement.spacedBy(5.dp),
                ) {
                    DriveSpeed.entries.forEach { speed ->
                        SpeedChip(
                            speed = speed,
                            selected = state.speed == speed,
                            onClick = { onSpeedSelected(speed) },
                            modifier = Modifier.weight(1f),
                        )
                    }
                }
                Spacer(Modifier.height(8.dp))
                DriveReadout(state = state)
            }
        }
    }
}

@Composable
private fun DrivePad(
    modifier: Modifier,
    activeKeys: Set<DriveKey>,
    enabled: Boolean,
    onDrivePress: (DriveKey) -> Unit,
    onDriveRelease: (DriveKey) -> Unit,
) {
    Column(modifier = modifier, verticalArrangement = Arrangement.spacedBy(6.dp)) {
        Row(horizontalArrangement = Arrangement.spacedBy(6.dp)) {
            Spacer(Modifier.weight(1f))
            HoldKey(
                label = "▲", caption = "前进", key = DriveKey.FORWARD,
                active = DriveKey.FORWARD in activeKeys, enabled = enabled,
                onPress = onDrivePress, onRelease = onDriveRelease,
                modifier = Modifier.weight(1f).height(54.dp), primary = true,
            )
            Spacer(Modifier.weight(1f))
        }
        Row(horizontalArrangement = Arrangement.spacedBy(6.dp)) {
            HoldKey(
                label = "◀", caption = "左移", key = DriveKey.STRAFE_LEFT,
                active = DriveKey.STRAFE_LEFT in activeKeys, enabled = enabled,
                onPress = onDrivePress, onRelease = onDriveRelease,
                modifier = Modifier.weight(1f).height(54.dp),
            )
            Box(
                modifier = Modifier.weight(1f).height(54.dp).clip(RoundedCornerShape(14.dp))
                    .background(Panel.copy(alpha = 0.55f)).border(1.dp, Stroke, RoundedCornerShape(14.dp)),
                contentAlignment = Alignment.Center,
            ) {
                Text(
                    text = "DRIVE",
                    color = TextMuted,
                    fontFamily = FontFamily.Monospace,
                    fontWeight = FontWeight.Bold,
                    fontSize = 8.sp,
                    letterSpacing = 0.8.sp,
                )
            }
            HoldKey(
                label = "▶", caption = "右移", key = DriveKey.STRAFE_RIGHT,
                active = DriveKey.STRAFE_RIGHT in activeKeys, enabled = enabled,
                onPress = onDrivePress, onRelease = onDriveRelease,
                modifier = Modifier.weight(1f).height(54.dp),
            )
        }
        Row(horizontalArrangement = Arrangement.spacedBy(6.dp)) {
            Spacer(Modifier.weight(1f))
            HoldKey(
                label = "▼", caption = "后退", key = DriveKey.BACKWARD,
                active = DriveKey.BACKWARD in activeKeys, enabled = enabled,
                onPress = onDrivePress, onRelease = onDriveRelease,
                modifier = Modifier.weight(1f).height(54.dp),
            )
            Spacer(Modifier.weight(1f))
        }
    }
}

/**
 * A hold-to-drive key. It keeps ownership of the pointer even when the finger drifts a little,
 * and releases on up/cancellation via `finally`. No click-to-toggle and no sticky motion.
 */
@Composable
private fun HoldKey(
    label: String,
    caption: String,
    key: DriveKey,
    active: Boolean,
    enabled: Boolean,
    onPress: (DriveKey) -> Unit,
    onRelease: (DriveKey) -> Unit,
    modifier: Modifier = Modifier,
    primary: Boolean = false,
) {
    val press by rememberUpdatedState(onPress)
    val release by rememberUpdatedState(onRelease)
    val shape = RoundedCornerShape(14.dp)
    val fill = when {
        active -> Accent
        primary -> Accent.copy(alpha = 0.12f)
        else -> PanelRaised
    }
    val outline = when {
        active -> Accent
        primary -> Accent.copy(alpha = 0.42f)
        else -> StrokeBright
    }
    val ink = if (active) OnAccent else TextPrimary
    val captionInk = if (active) OnAccent.copy(alpha = 0.82f) else TextSecondary
    Box(
        modifier = modifier
            .clip(shape)
            .background(fill, shape)
            .border(1.dp, outline, shape)
            .semantics(mergeDescendants = true) {
                role = Role.Button
                contentDescription = "按住${caption}"
                stateDescription = when {
                    active -> "正在输出"
                    enabled -> "未按下"
                    else -> "不可用"
                }
            }
            .pointerInput(key, enabled) {
                awaitEachGesture {
                    val down = awaitFirstDown(requireUnconsumed = false)
                    if (!enabled) return@awaitEachGesture
                    down.consume()
                    press(key)
                    try {
                        while (true) {
                            val event = awaitPointerEvent()
                            val change = event.changes.firstOrNull { it.id == down.id } ?: break
                            if (!change.pressed) {
                                change.consume()
                                break
                            }
                            // Claim movement so a nearby scroll container does not steal a
                            // held drive key. The motor stops only on release/cancel.
                            change.consume()
                        }
                    } finally {
                        release(key)
                    }
                }
            },
        contentAlignment = Alignment.Center,
    ) {
        Column(horizontalAlignment = Alignment.CenterHorizontally) {
            Text(
                text = label,
                color = ink,
                fontSize = if (primary) 18.sp else 16.sp,
                lineHeight = 18.sp,
                fontWeight = FontWeight.Bold,
            )
            Text(
                text = caption,
                color = captionInk,
                fontSize = 11.sp,
                lineHeight = 14.sp,
                fontWeight = FontWeight.Medium,
            )
        }
    }
}

@Composable
private fun SpeedChip(speed: DriveSpeed, selected: Boolean, onClick: () -> Unit, modifier: Modifier = Modifier) {
    val shape = RoundedCornerShape(10.dp)
    Column(
        modifier = modifier
            .height(46.dp)
            .clip(shape)
            .background(if (selected) Accent.copy(alpha = 0.18f) else PanelRaised, shape)
            .border(1.dp, if (selected) Accent else Stroke, shape)
            .clickable(onClick = onClick)
            .semantics(mergeDescendants = true) {
                role = Role.RadioButton
                stateDescription = if (selected) "已选择" else "未选择"
            },
        verticalArrangement = Arrangement.Center,
        horizontalAlignment = Alignment.CenterHorizontally,
    ) {
        Text(
            text = speed.label,
            color = if (selected) Accent else TextPrimary,
            style = MaterialTheme.typography.labelMedium,
            fontWeight = FontWeight.SemiBold,
            lineHeight = 15.sp,
        )
        Text(
            text = format(speed.metersPerSecond, 2),
            color = if (selected) Accent else TextSecondary,
            fontFamily = FontFamily.Monospace,
            fontSize = 9.sp,
            lineHeight = 11.sp,
        )
    }
}

@Composable
private fun DriveReadout(state: AppUiState) {
    val vector = if (state.driveSource == com.carpilot.android.DriveSource.AI) null else DriveMath.compute(state.activeKeys, state.speed)
    val text = when {
        state.aiExecuting -> "AI 正在接管底盘"
        state.activeKeys.isEmpty() -> "待命 · 零速度"
        vector != null -> "vx ${format(vector.vx, 2)}  wz ${format(vector.wz, 2)}"
        else -> "待命 · 零速度"
    }
    val color = when {
        state.aiExecuting -> Amber
        state.activeKeys.isNotEmpty() -> Accent
        else -> TextMuted
    }
    Text(
        text = text,
        color = color,
        fontFamily = FontFamily.Monospace,
        fontSize = 10.sp,
        maxLines = 1,
        overflow = TextOverflow.Ellipsis,
    )
}

@OptIn(ExperimentalLayoutApi::class)
@Composable
private fun ServoShelf(enabled: Boolean, onServoPreset: (Map<Joint, Int>) -> Unit) {
    CockpitPanel(modifier = Modifier.fillMaxWidth(), padding = PaddingValues(12.dp)) {
        SectionHeader(index = "02", title = "快捷舵机", hint = "参考车预设")
        Spacer(Modifier.height(9.dp))
        FlowRow(
            modifier = Modifier.fillMaxWidth().alpha(if (enabled) 1f else 0.42f),
            maxItemsInEachRow = 3,
            horizontalArrangement = Arrangement.spacedBy(7.dp),
            verticalArrangement = Arrangement.spacedBy(7.dp),
        ) {
            SERVO_PRESETS.forEach { preset ->
                val shape = RoundedCornerShape(11.dp)
                Column(
                    modifier = Modifier
                        .weight(1f)
                        .height(47.dp)
                        .clip(shape)
                        .background(PanelRaised, shape)
                        .border(1.dp, Stroke, shape)
                        .clickable(enabled = enabled, onClick = { onServoPreset(preset.targets) })
                        .semantics(mergeDescendants = true) {
                            role = Role.Button
                            contentDescription = "${preset.label}，${preset.detail}"
                        }
                        .padding(horizontal = 4.dp),
                    verticalArrangement = Arrangement.Center,
                    horizontalAlignment = Alignment.CenterHorizontally,
                ) {
                    Text(
                        text = preset.label,
                        color = TextPrimary,
                        fontSize = 12.sp,
                        lineHeight = 15.sp,
                        fontWeight = FontWeight.SemiBold,
                        maxLines = 1,
                    )
                    Text(
                        text = preset.detail,
                        color = TextSecondary,
                        fontFamily = FontFamily.Monospace,
                        fontSize = 8.sp,
                        lineHeight = 11.sp,
                        maxLines = 1,
                    )
                }
            }
        }
        Spacer(Modifier.height(7.dp))
        Text(
            text = "仅发送单个舵机脉冲。首次实车使用前请核对云台、夹爪方向与标定。",
            style = MaterialTheme.typography.labelSmall,
            color = TextMuted,
        )
    }
}

private fun format(value: Double, digits: Int): String =
    String.format(Locale.US, "%.${digits}f", value)
