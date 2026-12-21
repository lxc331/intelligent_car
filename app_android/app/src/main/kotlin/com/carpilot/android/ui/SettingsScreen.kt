package com.carpilot.android.ui

import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.clickable
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.PaddingValues
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.lazy.LazyColumn
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.text.KeyboardOptions
import androidx.compose.material3.CircularProgressIndicator
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedTextField
import androidx.compose.material3.OutlinedTextFieldDefaults
import androidx.compose.material3.Switch
import androidx.compose.material3.SwitchDefaults
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.runtime.Composable
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.semantics.Role
import androidx.compose.ui.semantics.role
import androidx.compose.ui.semantics.semantics
import androidx.compose.ui.semantics.stateDescription
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.input.KeyboardType
import androidx.compose.ui.text.input.PasswordVisualTransformation
import androidx.compose.ui.text.input.VisualTransformation
import androidx.compose.ui.text.style.TextOverflow
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import com.carpilot.android.AppUiState
import com.carpilot.android.LinkState
import com.carpilot.android.core.AiEndpoint
import com.carpilot.android.core.AiProvider
import com.carpilot.android.core.VehicleProfile
import com.carpilot.android.ui.components.ActionTone
import com.carpilot.android.ui.components.CockpitButton
import com.carpilot.android.ui.components.CockpitPanel
import com.carpilot.android.ui.components.SectionHeader
import com.carpilot.android.ui.components.StatusPill
import com.carpilot.android.ui.theme.Accent
import com.carpilot.android.ui.theme.AccentDeep
import com.carpilot.android.ui.theme.Amber
import com.carpilot.android.ui.theme.Danger
import com.carpilot.android.ui.theme.DangerDeep
import com.carpilot.android.ui.theme.Good
import com.carpilot.android.ui.theme.InkDeep
import com.carpilot.android.ui.theme.OnAccent
import com.carpilot.android.ui.theme.PanelRaised
import com.carpilot.android.ui.theme.Stroke
import com.carpilot.android.ui.theme.StrokeBright
import com.carpilot.android.ui.theme.TextMuted
import com.carpilot.android.ui.theme.TextPrimary
import com.carpilot.android.ui.theme.TextSecondary

@Composable
fun SettingsScreen(
    state: AppUiState,
    onVehicleSelect: (String) -> Unit,
    onHostChange: (String) -> Unit,
    onWsPortChange: (String) -> Unit,
    onCameraPortChange: (String) -> Unit,
    onConnect: () -> Unit,
    onDisconnect: () -> Unit,
    onProviderChange: (AiProvider) -> Unit,
    onBaseUrlChange: (String) -> Unit,
    onModelChange: (String) -> Unit,
    onApiKeyChange: (String) -> Unit,
    onAutoExecuteChange: (Boolean) -> Unit,
) {
    LazyColumn(
        modifier = Modifier.fillMaxSize(),
        contentPadding = PaddingValues(start = 14.dp, end = 14.dp, top = 8.dp, bottom = 20.dp),
        verticalArrangement = Arrangement.spacedBy(10.dp),
    ) {
        item(key = "heading") {
            Column {
                Text("车辆与模型", style = MaterialTheme.typography.headlineSmall, color = TextPrimary)
                Text(
                    text = "选车、连接、模型参数与安全边界都集中在这里",
                    style = MaterialTheme.typography.bodySmall,
                    color = TextSecondary,
                )
            }
        }
        item(key = "vehicle") {
            VehicleSelectorPanel(state = state, onVehicleSelect = onVehicleSelect)
        }
        item(key = "connection") {
            ConnectionPanel(
                state = state,
                onHostChange = onHostChange,
                onWsPortChange = onWsPortChange,
                onCameraPortChange = onCameraPortChange,
                onConnect = onConnect,
                onDisconnect = onDisconnect,
            )
        }
        item(key = "ai") {
            AiSettingsPanel(
                state = state,
                onProviderChange = onProviderChange,
                onBaseUrlChange = onBaseUrlChange,
                onModelChange = onModelChange,
                onApiKeyChange = onApiKeyChange,
                onAutoExecuteChange = onAutoExecuteChange,
            )
        }
        item(key = "safety") { SafetyPanel() }
        item(key = "footer") {
            Text(
                text = "CARPILOT ANDROID · v1.0  /  仅用于获授权的车辆与场地",
                color = TextMuted,
                fontFamily = FontFamily.Monospace,
                fontSize = 10.sp,
                modifier = Modifier.fillMaxWidth().padding(top = 4.dp),
            )
        }
    }
}

@Composable
private fun VehicleSelectorPanel(
    state: AppUiState,
    onVehicleSelect: (String) -> Unit,
) {
    val selected = state.vehicles.firstOrNull { it.id == state.selectedVehicleId }
    CockpitPanel(modifier = Modifier.fillMaxWidth()) {
        SectionHeader(index = "01", title = "选择小车", hint = "四车展示 · 一次单控") {
            StatusPill(
                text = selected?.name ?: "未选择",
                color = if (state.link == LinkState.CONNECTED) Good else Accent,
            )
        }
        Spacer(Modifier.height(8.dp))
        Column(verticalArrangement = Arrangement.spacedBy(6.dp)) {
            state.vehicles.chunked(2).forEach { rowVehicles ->
                Row(
                    modifier = Modifier.fillMaxWidth(),
                    horizontalArrangement = Arrangement.spacedBy(6.dp),
                ) {
                    rowVehicles.forEach { vehicle ->
                        VehicleChoice(
                            vehicle = vehicle,
                            selected = vehicle.id == state.selectedVehicleId,
                            onClick = { onVehicleSelect(vehicle.id) },
                            modifier = Modifier.weight(1f),
                        )
                    }
                }
            }
        }
        Spacer(Modifier.height(8.dp))
        if (selected != null) {
            Text(
                text = "${selected.name} · ${selected.networkHint}",
                style = MaterialTheme.typography.labelSmall,
                color = TextSecondary,
            )
            Spacer(Modifier.height(4.dp))
        }
        Text(
            text = "切换车辆会先向原车发送零速度并断开，随后取消 AI 请求、执行和待确认计划。其他三辆车不会被操作。",
            style = MaterialTheme.typography.labelSmall,
            color = Amber,
        )
    }
}

@Composable
private fun VehicleChoice(
    vehicle: VehicleProfile,
    selected: Boolean,
    onClick: () -> Unit,
    modifier: Modifier = Modifier,
) {
    val shape = RoundedCornerShape(11.dp)
    Column(
        modifier = modifier
            .height(52.dp)
            .clip(shape)
            .background(if (selected) AccentDeep.copy(alpha = 0.72f) else PanelRaised, shape)
            .border(1.dp, if (selected) Accent.copy(alpha = 0.9f) else Stroke, shape)
            .clickable(onClick = onClick)
            .semantics(mergeDescendants = true) {
                role = Role.RadioButton
                stateDescription = if (selected) "已选择当前车辆" else "未选择"
            },
        verticalArrangement = Arrangement.Center,
        horizontalAlignment = Alignment.CenterHorizontally,
    ) {
        Text(
            text = vehicle.name,
            color = if (selected) Accent else TextPrimary,
            style = MaterialTheme.typography.labelLarge,
            fontWeight = if (selected) FontWeight.Bold else FontWeight.Medium,
            maxLines = 1,
        )
        Spacer(Modifier.height(1.dp))
        Text(
            text = vehicle.role.substringAfter(" · "),
            color = if (selected) Accent.copy(alpha = 0.88f) else TextSecondary,
            fontSize = 10.sp,
            maxLines = 1,
            overflow = TextOverflow.Ellipsis,
        )
    }
}

@Composable
private fun ConnectionPanel(
    state: AppUiState,
    onHostChange: (String) -> Unit,
    onWsPortChange: (String) -> Unit,
    onCameraPortChange: (String) -> Unit,
    onConnect: () -> Unit,
    onDisconnect: () -> Unit,
) {
    val connecting = state.link == LinkState.CONNECTING
    val connected = state.link == LinkState.CONNECTED
    val (pillText, pillColor) = when (state.link) {
        LinkState.CONNECTED -> "已连接" to Good
        LinkState.CONNECTING -> "连接中" to Amber
        LinkState.DISCONNECTED -> "未连接" to TextMuted
    }
    CockpitPanel(modifier = Modifier.fillMaxWidth()) {
        SectionHeader(index = "02", title = "车辆连接", hint = "局域网") {
            StatusPill(text = pillText, color = pillColor)
        }
        Spacer(Modifier.height(10.dp))
        Text("车辆地址", style = MaterialTheme.typography.labelMedium, color = TextSecondary)
        Spacer(Modifier.height(4.dp))
        OutlinedTextField(
            value = state.host,
            onValueChange = onHostChange,
            modifier = Modifier.fillMaxWidth(),
            enabled = !connecting,
            singleLine = true,
                    placeholder = { Text("例如 192.168.150.3 或现场 IP", color = TextMuted, style = MaterialTheme.typography.bodyMedium) },
            textStyle = MaterialTheme.typography.bodyMedium.copy(color = TextPrimary, fontFamily = FontFamily.Monospace),
            shape = RoundedCornerShape(13.dp),
            keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Uri),
            colors = cockpitFieldColors(),
        )
        Spacer(Modifier.height(8.dp))
        Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(9.dp)) {
            Column(modifier = Modifier.weight(1f)) {
                Text("rosbridge 端口", style = MaterialTheme.typography.labelMedium, color = TextSecondary)
                Spacer(Modifier.height(4.dp))
                OutlinedTextField(
                    value = state.wsPort,
                    onValueChange = onWsPortChange,
                    modifier = Modifier.fillMaxWidth(),
                    enabled = !connecting,
                    singleLine = true,
                    placeholder = { Text("9090", color = TextMuted, style = MaterialTheme.typography.bodyMedium) },
                    textStyle = MaterialTheme.typography.bodyMedium.copy(color = TextPrimary, fontFamily = FontFamily.Monospace),
                    shape = RoundedCornerShape(13.dp),
                    keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Number),
                    colors = cockpitFieldColors(),
                )
            }
            Column(modifier = Modifier.weight(1f)) {
                Text("摄像头端口", style = MaterialTheme.typography.labelMedium, color = TextSecondary)
                Spacer(Modifier.height(4.dp))
                OutlinedTextField(
                    value = state.cameraPort,
                    onValueChange = onCameraPortChange,
                    modifier = Modifier.fillMaxWidth(),
                    enabled = !connecting,
                    singleLine = true,
                    placeholder = { Text("8080", color = TextMuted, style = MaterialTheme.typography.bodyMedium) },
                    textStyle = MaterialTheme.typography.bodyMedium.copy(color = TextPrimary, fontFamily = FontFamily.Monospace),
                    shape = RoundedCornerShape(13.dp),
                    keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Number),
                    colors = cockpitFieldColors(),
                )
            }
        }
        Spacer(Modifier.height(9.dp))

        if (state.linkError != null) {
            MessageStrip(text = state.linkError, color = Danger, fill = DangerDeep.copy(alpha = 0.7f))
            Spacer(Modifier.height(8.dp))
        } else if (connecting) {
            Row(verticalAlignment = Alignment.CenterVertically, modifier = Modifier.padding(bottom = 8.dp)) {
                CircularProgressIndicator(modifier = Modifier.height(14.dp), color = Amber, strokeWidth = 2.dp)
                Spacer(Modifier.width(8.dp))
                Text("正在连接车辆与会话…", style = MaterialTheme.typography.bodySmall, color = Amber)
            }
        } else {
            val noticeColor = if (connected) Good else TextSecondary
            Text(
                text = state.linkNotice,
                style = MaterialTheme.typography.bodySmall,
                color = noticeColor,
                modifier = Modifier.padding(bottom = 8.dp),
            )
        }

        Row(
            modifier = Modifier.fillMaxWidth(),
            horizontalArrangement = Arrangement.spacedBy(8.dp),
            verticalAlignment = Alignment.CenterVertically,
        ) {
            CockpitButton(
                text = if (connected) "重新连接" else "连接车辆",
                onClick = onConnect,
                enabled = !connecting,
                modifier = Modifier.weight(1f),
            )
            CockpitButton(
                text = "断开连接",
                onClick = onDisconnect,
                tone = ActionTone.SECONDARY,
                enabled = state.link != LinkState.DISCONNECTED,
                modifier = Modifier.weight(1f),
            )
        }
        Spacer(Modifier.height(9.dp))
        Text(
            text = "workspace 连接 ws://地址:${state.wsPort.ifBlank { "9090" }}/；视频连接 http://地址:${state.cameraPort.ifBlank { "8080" }}/stream?topic=/image_raw&type=mjpeg。需要小车端已启动 rosbridge_websocket 与 web_video_server。",
            style = MaterialTheme.typography.labelSmall,
            color = TextMuted,
        )
    }
}

@Composable
private fun AiSettingsPanel(
    state: AppUiState,
    onProviderChange: (AiProvider) -> Unit,
    onBaseUrlChange: (String) -> Unit,
    onModelChange: (String) -> Unit,
    onApiKeyChange: (String) -> Unit,
    onAutoExecuteChange: (Boolean) -> Unit,
) {
    var revealKey by remember { mutableStateOf(false) }
    CockpitPanel(modifier = Modifier.fillMaxWidth()) {
        SectionHeader(index = "03", title = "AI 大模型", hint = "OpenAI 兼容接口")
        Spacer(Modifier.height(9.dp))
        Row(
            modifier = Modifier.fillMaxWidth(),
            horizontalArrangement = Arrangement.spacedBy(7.dp),
        ) {
            AiProvider.entries.forEach { provider ->
                val selected = state.aiProvider == provider
                val shape = RoundedCornerShape(11.dp)
                Column(
                    modifier = Modifier
                        .weight(1f)
                        .height(43.dp)
                        .clip(shape)
                        .background(if (selected) AccentDeep.copy(alpha = 0.7f) else PanelRaised, shape)
                        .border(1.dp, if (selected) Accent.copy(alpha = 0.8f) else Stroke, shape)
                        .clickable { onProviderChange(provider) }
                        .semantics(mergeDescendants = true) {
                            role = Role.RadioButton
                            stateDescription = if (selected) "已选择" else "未选择"
                        },
                    verticalArrangement = Arrangement.Center,
                    horizontalAlignment = Alignment.CenterHorizontally,
                ) {
                    Text(
                        text = provider.label,
                        color = if (selected) Accent else TextSecondary,
                        style = MaterialTheme.typography.labelMedium,
                        fontWeight = if (selected) FontWeight.Bold else FontWeight.Medium,
                        maxLines = 1,
                    )
                }
            }
        }
        Spacer(Modifier.height(10.dp))
        FieldLabel("API Base URL")
        OutlinedTextField(
            value = state.aiBaseUrl,
            onValueChange = onBaseUrlChange,
            modifier = Modifier.fillMaxWidth(),
            singleLine = true,
            placeholder = {
                Text(
                    text = when (state.aiProvider) {
                        AiProvider.DEEPSEEK -> "https://api.deepseek.com"
                        AiProvider.QWEN -> "https://dashscope.aliyuncs.com/compatible-mode/v1"
                        AiProvider.CUSTOM -> "https://你的网关/v1"
                    },
                    color = TextMuted,
                    style = MaterialTheme.typography.bodyMedium,
                )
            },
            textStyle = MaterialTheme.typography.bodySmall.copy(color = TextPrimary, fontFamily = FontFamily.Monospace),
            shape = RoundedCornerShape(13.dp),
            keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Uri),
            colors = cockpitFieldColors(),
            supportingText = {
                val effectiveBase = state.aiBaseUrl.ifBlank {
                    state.aiProvider.defaultBaseUrl.ifBlank { "https://…/v1" }
                }
                Text(
                    text = "POST ${AiEndpoint.chatCompletions(effectiveBase)}",
                    color = TextMuted,
                    fontFamily = FontFamily.Monospace,
                    fontSize = 9.sp,
                    maxLines = 1,
                    overflow = TextOverflow.Ellipsis,
                )
            },
        )
        Spacer(Modifier.height(4.dp))
        FieldLabel("模型名称")
        OutlinedTextField(
            value = state.aiModel,
            onValueChange = onModelChange,
            modifier = Modifier.fillMaxWidth(),
            singleLine = true,
            placeholder = {
                Text(
                    text = when (state.aiProvider) {
                        AiProvider.CUSTOM -> "你的模型 ID"
                        else -> state.aiProvider.defaultModel
                    },
                    color = TextMuted,
                    style = MaterialTheme.typography.bodyMedium,
                )
            },
            textStyle = MaterialTheme.typography.bodySmall.copy(color = TextPrimary, fontFamily = FontFamily.Monospace),
            shape = RoundedCornerShape(13.dp),
            colors = cockpitFieldColors(),
        )
        Spacer(Modifier.height(8.dp))
        FieldLabel("API Key")
        OutlinedTextField(
            value = state.aiApiKey,
            onValueChange = onApiKeyChange,
            modifier = Modifier.fillMaxWidth(),
            singleLine = true,
            placeholder = { Text("粘贴 API Key（仅内存保存）", color = TextMuted, style = MaterialTheme.typography.bodyMedium) },
            textStyle = MaterialTheme.typography.bodySmall.copy(color = TextPrimary, fontFamily = FontFamily.Monospace),
            shape = RoundedCornerShape(13.dp),
            visualTransformation = if (revealKey) VisualTransformation.None else PasswordVisualTransformation(),
            keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Password),
            colors = cockpitFieldColors(),
            trailingIcon = {
                TextButton(onClick = { revealKey = !revealKey }) {
                    Text(
                        text = if (revealKey) "隐藏" else "显示",
                        color = Accent,
                        style = MaterialTheme.typography.labelMedium,
                    )
                }
            },
            supportingText = {
                Text(
                    text = "Key 不写入本地存储、不进入聊天记录与日志；关闭 App 后需重新输入。",
                    color = TextMuted,
                    style = MaterialTheme.typography.labelSmall,
                )
            },
        )
        Spacer(Modifier.height(6.dp))
        Row(
            modifier = Modifier.fillMaxWidth(),
            verticalAlignment = Alignment.CenterVertically,
        ) {
            Column(modifier = Modifier.weight(1f).padding(end = 8.dp)) {
                Text("生成后自动执行", style = MaterialTheme.typography.titleSmall, color = TextPrimary)
                Spacer(Modifier.height(2.dp))
                Text(
                    text = "默认关闭。开启后，只有计划非空、车辆在线且最近 3 秒内收到新画面才会自动启动；否则保留计划并提示原因。",
                    style = MaterialTheme.typography.bodySmall,
                    color = TextSecondary,
                )
            }
            Switch(
                checked = state.aiAutoExecute,
                onCheckedChange = onAutoExecuteChange,
                colors = SwitchDefaults.colors(
                    checkedThumbColor = OnAccent,
                    checkedTrackColor = Accent,
                    checkedBorderColor = Accent,
                    uncheckedThumbColor = TextSecondary,
                    uncheckedTrackColor = PanelRaised,
                    uncheckedBorderColor = StrokeBright,
                ),
            )
        }
        Spacer(Modifier.height(6.dp))
        Text(
            text = "当前请求端点只由上面的 Base URL 和模型名称决定；切换供应商会恢复对应默认值并清空已填写的 Key。DeepSeek 与通义千问使用各自官方兼容端点，自定义端点可接入其它兼容网关。",
            style = MaterialTheme.typography.labelSmall,
            color = TextMuted,
        )
    }
}

@Composable
private fun SafetyPanel() {
    CockpitPanel(modifier = Modifier.fillMaxWidth()) {
        SectionHeader(index = "04", title = "安全边界", hint = "实车使用前请阅读")
        Spacer(Modifier.height(7.dp))
        SafetyRow(
            title = "控制互斥与零速",
            body = "按住方向键时不能启动 AI；松开按键、离开遥控页、切到后台、断开连接、切换车辆或点击急停都会发送零速度。计划只在执行期间接管底盘。",
        )
        SafetyRow(
            title = "多车切换与巡航边界",
            body = "一次只连接并驾驶一辆车。切换会先向原车发送零速度再断开，并取消 AI 请求、执行和待确认计划。本 App 不参与自动巡航、红绿灯停车、避障或会车调度；请勿在车辆自动巡航时用本 App 接管底盘。",
        )
        SafetyRow(
            title = "AI 安全闸",
            body = "模型只能返回严格 JSON 动作计划；速度、时长、舵机范围经 App 校验后才可执行。每次执行前与执行中持续检查连接和画面新鲜度，超过 3 秒没有新帧自动停车。",
        )
        SafetyRow(
            title = "急停不等于舵机回零",
            body = "顶部急停会停止底盘、取消 AI 计划与生成，并清空待确认计划。已经发给舵机的单次动作可能继续完成，不会自动回到初始位置。",
        )
        SafetyRow(
            title = "舵机预设因车而异",
            body = "快捷舵机位置与提示词中的标定来自参考车（1 号车）。不同车辆的云台、夹爪方向或脉冲范围可能不同；首次实车请先架空或断开动力核对，再从慢速开始测试。",
        )
        SafetyRow(
            title = "网络与密钥",
            body = "API Key 只保留在本次运行的内存中。车辆连接使用局域网明文 ws/http，请只在可信网络使用；对公网模型服务请使用 https://，并注意模型服务会收到你的文本指令与遥测片段。",
        )
    }
}

@Composable
private fun SafetyRow(title: String, body: String) {
    Row(modifier = Modifier.fillMaxWidth().padding(vertical = 5.dp), verticalAlignment = Alignment.Top) {
        Text("◆", color = Accent.copy(alpha = 0.75f), fontSize = 9.sp, modifier = Modifier.padding(top = 4.dp))
        Spacer(Modifier.width(8.dp))
        Column(modifier = Modifier.weight(1f)) {
            Text(title, style = MaterialTheme.typography.titleSmall, color = TextPrimary)
            Spacer(Modifier.height(1.dp))
            Text(body, style = MaterialTheme.typography.bodySmall, color = TextSecondary)
        }
    }
}

@Composable
private fun FieldLabel(text: String) {
    Text(text = text, style = MaterialTheme.typography.labelMedium, color = TextSecondary)
    Spacer(Modifier.height(4.dp))
}

@Composable
private fun MessageStrip(text: String, color: Color, fill: Color) {
    Text(
        text = text,
        color = color,
        style = MaterialTheme.typography.bodySmall,
        modifier = Modifier
            .fillMaxWidth()
            .clip(RoundedCornerShape(10.dp))
            .background(fill)
            .border(1.dp, color.copy(alpha = 0.32f), RoundedCornerShape(10.dp))
            .padding(horizontal = 10.dp, vertical = 7.dp),
    )
}

@Composable
private fun cockpitFieldColors() = OutlinedTextFieldDefaults.colors(
    focusedTextColor = TextPrimary,
    unfocusedTextColor = TextPrimary,
    disabledTextColor = TextSecondary,
    cursorColor = Accent,
    focusedBorderColor = Accent.copy(alpha = 0.75f),
    unfocusedBorderColor = StrokeBright,
    disabledBorderColor = Stroke,
    focusedContainerColor = InkDeep,
    unfocusedContainerColor = InkDeep,
    disabledContainerColor = PanelRaised.copy(alpha = 0.5f),
    focusedLabelColor = Accent,
    unfocusedLabelColor = TextSecondary,
    focusedPlaceholderColor = TextMuted,
    unfocusedPlaceholderColor = TextMuted,
    disabledPlaceholderColor = TextMuted,
    errorBorderColor = Danger,
    errorCursorColor = Danger,
)
