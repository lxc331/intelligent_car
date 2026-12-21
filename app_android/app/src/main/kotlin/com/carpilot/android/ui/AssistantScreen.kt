package com.carpilot.android.ui

import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.clickable
import androidx.compose.foundation.horizontalScroll
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.PaddingValues
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.imePadding
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.layout.widthIn
import androidx.compose.foundation.lazy.LazyColumn
import androidx.compose.foundation.lazy.items
import androidx.compose.foundation.lazy.rememberLazyListState
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.shape.CircleShape
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.text.KeyboardActions
import androidx.compose.foundation.text.KeyboardOptions
import androidx.compose.material3.CircularProgressIndicator
import androidx.compose.material3.HorizontalDivider
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedTextField
import androidx.compose.material3.OutlinedTextFieldDefaults
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.alpha
import androidx.compose.ui.draw.clip
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.platform.LocalFocusManager
import androidx.compose.ui.semantics.Role
import androidx.compose.ui.semantics.contentDescription
import androidx.compose.ui.semantics.role
import androidx.compose.ui.semantics.semantics
import androidx.compose.ui.semantics.stateDescription
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.input.ImeAction
import androidx.compose.ui.text.input.KeyboardCapitalization
import androidx.compose.ui.text.style.TextOverflow
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import com.carpilot.android.AppUiState
import com.carpilot.android.ChatMessage
import com.carpilot.android.ChatRole
import com.carpilot.android.LinkState
import com.carpilot.android.core.AiPlan
import com.carpilot.android.core.PlanFormatter
import com.carpilot.android.data.CameraState
import com.carpilot.android.ui.components.ActionTone
import com.carpilot.android.ui.components.CockpitButton
import com.carpilot.android.ui.components.CockpitPanel
import com.carpilot.android.ui.components.StatusPill
import com.carpilot.android.ui.theme.Accent
import com.carpilot.android.ui.theme.AccentDeep
import com.carpilot.android.ui.theme.Amber
import com.carpilot.android.ui.theme.AmberDeep
import com.carpilot.android.ui.theme.Danger
import com.carpilot.android.ui.theme.DangerDeep
import com.carpilot.android.ui.theme.Good
import com.carpilot.android.ui.theme.Ink
import com.carpilot.android.ui.theme.OnAccent
import com.carpilot.android.ui.theme.Panel
import com.carpilot.android.ui.theme.PanelRaised
import com.carpilot.android.ui.theme.Stroke
import com.carpilot.android.ui.theme.StrokeBright
import com.carpilot.android.ui.theme.TextMuted
import com.carpilot.android.ui.theme.TextPrimary
import com.carpilot.android.ui.theme.TextSecondary

private val EXAMPLE_COMMANDS = listOf(
    "前进 1 秒后停车",
    "左转 0.5 秒，再前进 0.5 秒",
    "张开夹爪",
    "原地等待 1 秒",
)

@Composable
fun AssistantScreen(
    state: AppUiState,
    onInputChange: (String) -> Unit,
    onSubmit: () -> Unit,
    onToggleStep: (Int) -> Unit,
    onDiscardPlan: () -> Unit,
    onExecutePlan: () -> Unit,
) {
    val listState = rememberLazyListState()
    val showWelcome = state.chat.isEmpty() && !state.aiGenerating && state.aiPendingPlan == null
    val showPlan = state.aiPendingPlan != null && !state.aiGenerating
    val totalItems = (if (showWelcome) 1 else 0) + state.chat.size +
        (if (state.aiGenerating) 1 else 0) + (if (showPlan) 1 else 0) + 1

    // Follow the newest turn / plan, but never fight the user while a plan is executing.
    LaunchedEffect(state.chat.size, state.aiPendingPlan != null, state.aiGenerating) {
        if (state.chat.isNotEmpty() || state.aiPendingPlan != null) {
            listState.scrollToItem((totalItems - 1).coerceAtLeast(0))
        }
    }

    Column(modifier = Modifier.fillMaxSize().imePadding()) {
        AssistantHeader(state = state)

        Row(
            modifier = Modifier
                .fillMaxWidth()
                .horizontalScroll(rememberScrollState())
                .padding(horizontal = 14.dp, vertical = 2.dp),
            horizontalArrangement = Arrangement.spacedBy(7.dp),
        ) {
            EXAMPLE_COMMANDS.forEach { example ->
                val enabled = !state.aiGenerating && !state.aiExecuting
                val shape = RoundedCornerShape(50)
                Text(
                    text = example,
                    color = if (enabled) TextSecondary else TextMuted,
                    style = MaterialTheme.typography.labelMedium,
                    modifier = Modifier
                        .clip(shape)
                        .background(Panel, shape)
                        .border(1.dp, Stroke, shape)
                        .clickable(enabled = enabled) { onInputChange(example) }
                        .padding(horizontal = 11.dp, vertical = 7.dp),
                )
            }
        }

        LazyColumn(
            state = listState,
            modifier = Modifier.weight(1f).fillMaxWidth(),
            contentPadding = PaddingValues(horizontal = 14.dp, vertical = 8.dp),
            verticalArrangement = Arrangement.spacedBy(9.dp),
        ) {
            if (showWelcome) {
                item(key = "welcome") { WelcomeCard() }
            }
            items(items = state.chat, key = { it.id }) { message ->
                ChatRow(message = message)
            }
            if (state.aiGenerating) {
                item(key = "generating") { ThinkingCard(state = state) }
            }
            if (showPlan) {
                val plan = state.aiPendingPlan
                if (plan != null) {
                    item(key = "plan") {
                        PlanCard(
                            state = state,
                            plan = plan,
                            onToggleStep = onToggleStep,
                            onDiscardPlan = onDiscardPlan,
                            onExecutePlan = onExecutePlan,
                        )
                    }
                }
            }
            item(key = "list-end") { Spacer(Modifier.height(2.dp)) }
        }

        val error = state.aiError
        if (error != null) {
            Row(
                modifier = Modifier
                    .fillMaxWidth()
                    .padding(horizontal = 14.dp, vertical = 4.dp)
                    .clip(RoundedCornerShape(11.dp))
                    .background(DangerDeep.copy(alpha = 0.72f))
                    .border(1.dp, Danger.copy(alpha = 0.36f), RoundedCornerShape(11.dp))
                    .padding(horizontal = 10.dp, vertical = 7.dp),
                verticalAlignment = Alignment.Top,
            ) {
                Text("!", color = Danger, fontWeight = FontWeight.Bold, fontSize = 13.sp)
                Spacer(Modifier.width(8.dp))
                Text(
                    text = error,
                    color = Color(0xFFFFC3C9),
                    style = MaterialTheme.typography.bodySmall,
                    maxLines = 3,
                    overflow = TextOverflow.Ellipsis,
                    modifier = Modifier.weight(1f),
                )
            }
        }

        Composer(
            state = state,
            onInputChange = onInputChange,
            onSubmit = onSubmit,
        )
    }
}

@Composable
private fun AssistantHeader(state: AppUiState) {
    val vehicleOnline = state.link == LinkState.CONNECTED
    val frameReady = vehicleOnline && state.cameraState is CameraState.Streaming && state.cameraFrame != null
    Row(
        modifier = Modifier.fillMaxWidth().padding(start = 16.dp, end = 14.dp, top = 8.dp, bottom = 4.dp),
        verticalAlignment = Alignment.CenterVertically,
    ) {
        Column(modifier = Modifier.weight(1f)) {
            Text("AI 指令台", style = MaterialTheme.typography.headlineSmall, color = TextPrimary)
            Text(
                text = "自然语言 → 校验计划 → 确认执行",
                style = MaterialTheme.typography.bodySmall,
                color = TextSecondary,
                maxLines = 1,
            )
        }
        Column(horizontalAlignment = Alignment.End, verticalArrangement = Arrangement.spacedBy(4.dp)) {
            StatusPill(
                text = if (vehicleOnline) "车辆在线" else "车辆离线",
                color = if (vehicleOnline) Good else TextMuted,
            )
            if (frameReady) {
                StatusPill(text = "画面就绪", color = Good)
            } else {
                StatusPill(
                    text = if (vehicleOnline) "等待画面" else "画面离线",
                    color = if (vehicleOnline) Amber else TextMuted,
                )
            }
        }
    }
}

@Composable
private fun WelcomeCard() {
    CockpitPanel(modifier = Modifier.fillMaxWidth(), padding = PaddingValues(16.dp)) {
        Text("告诉 AI 你想让小车做什么", style = MaterialTheme.typography.titleLarge, color = TextPrimary)
        Spacer(Modifier.height(5.dp))
        Text(
            text = "模型只负责生成结构化计划；App 会校验每一步的范围、时长和速度，再由你决定执行哪些步骤。",
            style = MaterialTheme.typography.bodyMedium,
            color = TextSecondary,
        )
        Spacer(Modifier.height(12.dp))
        WelcomeStep("01", "描述目标", "可用上方示例，或直接输入自然语言。")
        WelcomeStep("02", "检查动作", "逐项查看并勾选，不需要的步骤可以取消。")
        WelcomeStep("03", "确认执行", "执行前要求车辆在线且画面正常；可随时急停。")
        Spacer(Modifier.height(4.dp))
        Text(
            text = "大模型不会直接收到摄像头画面，也不能绕过安全校验下发任意 ROS 指令。",
            style = MaterialTheme.typography.labelSmall,
            color = TextMuted,
        )
    }
}

@Composable
private fun WelcomeStep(index: String, title: String, body: String) {
    Row(modifier = Modifier.fillMaxWidth().padding(vertical = 4.dp), verticalAlignment = Alignment.Top) {
        Text(
            text = index,
            color = Accent,
            fontFamily = FontFamily.Monospace,
            fontWeight = FontWeight.Bold,
            fontSize = 12.sp,
            modifier = Modifier.padding(top = 1.dp),
        )
        Spacer(Modifier.width(10.dp))
        Column(modifier = Modifier.weight(1f)) {
            Text(title, style = MaterialTheme.typography.titleSmall, color = TextPrimary)
            Text(body, style = MaterialTheme.typography.bodySmall, color = TextSecondary)
        }
    }
}

@Composable
private fun ChatRow(message: ChatMessage) {
    when (message.role) {
        ChatRole.USER -> {
            Box(modifier = Modifier.fillMaxWidth()) {
                Column(
                    modifier = Modifier
                        .align(Alignment.CenterEnd)
                        .fillMaxWidth(0.86f)
                        .widthIn(max = 330.dp)
                        .clip(RoundedCornerShape(16.dp, 16.dp, 4.dp, 16.dp))
                        .background(AccentDeep.copy(alpha = 0.74f))
                        .border(1.dp, Accent.copy(alpha = 0.28f), RoundedCornerShape(16.dp, 16.dp, 4.dp, 16.dp))
                        .padding(horizontal = 12.dp, vertical = 9.dp),
                    horizontalAlignment = Alignment.End,
                ) {
                    Text("你 / 指令", color = Accent, style = MaterialTheme.typography.labelSmall)
                    Spacer(Modifier.height(3.dp))
                    Text(message.text, style = MaterialTheme.typography.bodyLarge, color = TextPrimary)
                }
            }
        }
        ChatRole.ASSISTANT -> {
            Column(
                modifier = Modifier
                    .fillMaxWidth(0.94f)
                    .clip(RoundedCornerShape(16.dp, 16.dp, 16.dp, 4.dp))
                    .background(Panel)
                    .border(1.dp, Stroke, RoundedCornerShape(16.dp, 16.dp, 16.dp, 4.dp))
                    .padding(horizontal = 12.dp, vertical = 9.dp),
            ) {
                Row(verticalAlignment = Alignment.CenterVertically) {
                    Box(Modifier.size(6.dp).clip(CircleShape).background(Accent))
                    Spacer(Modifier.width(6.dp))
                    Text(
                        text = "CARPILOT AI",
                        color = Accent,
                        fontFamily = FontFamily.Monospace,
                        fontWeight = FontWeight.Bold,
                        fontSize = 10.sp,
                        letterSpacing = 0.8.sp,
                    )
                }
                Spacer(Modifier.height(4.dp))
                Text(message.text, style = MaterialTheme.typography.bodyMedium, color = TextPrimary)
            }
        }
        ChatRole.SYSTEM -> {
            val warning = listOf("失败", "中断", "异常", "未通过", "错误", "未执行", "无法").any { it in message.text }
            val tint = if (warning) Amber else TextSecondary
            val fill = if (warning) AmberDeep.copy(alpha = 0.55f) else PanelRaised.copy(alpha = 0.55f)
            Row(
                modifier = Modifier
                    .fillMaxWidth()
                    .clip(RoundedCornerShape(11.dp))
                    .background(fill)
                    .border(1.dp, tint.copy(alpha = 0.20f), RoundedCornerShape(11.dp))
                    .padding(horizontal = 10.dp, vertical = 7.dp),
                verticalAlignment = Alignment.Top,
            ) {
                Text(
                    text = if (warning) "!" else "i",
                    color = tint,
                    fontFamily = FontFamily.Monospace,
                    fontWeight = FontWeight.Bold,
                    fontSize = 12.sp,
                )
                Spacer(Modifier.width(8.dp))
                Text(
                    text = message.text,
                    color = if (warning) Color(0xFFFFD9A3) else TextSecondary,
                    style = MaterialTheme.typography.bodySmall,
                    modifier = Modifier.weight(1f),
                )
            }
        }
    }
}

@Composable
private fun ThinkingCard(state: AppUiState) {
    val model = state.aiModel.ifBlank { "未设置模型" }
    Row(
        modifier = Modifier
            .fillMaxWidth()
            .clip(RoundedCornerShape(14.dp))
            .background(Panel)
            .border(1.dp, Stroke, RoundedCornerShape(14.dp))
            .padding(horizontal = 12.dp, vertical = 10.dp),
        verticalAlignment = Alignment.CenterVertically,
    ) {
        CircularProgressIndicator(
            modifier = Modifier.size(15.dp),
            color = Accent,
            strokeWidth = 2.dp,
        )
        Spacer(Modifier.width(9.dp))
        Text(
            text = "正在请求 ${state.aiProvider.label} · $model 生成动作计划…",
            style = MaterialTheme.typography.bodySmall,
            color = TextSecondary,
            maxLines = 2,
            overflow = TextOverflow.Ellipsis,
            modifier = Modifier.weight(1f),
        )
    }
}

@Composable
private fun PlanCard(
    state: AppUiState,
    plan: AiPlan,
    onToggleStep: (Int) -> Unit,
    onDiscardPlan: () -> Unit,
    onExecutePlan: () -> Unit,
) {
    val executing = state.aiExecuting
    val selected = plan.steps.indices.filter { it in state.aiPlanChecked }
    val allSelectedDone = selected.isNotEmpty() && selected.all { it in state.aiPlanDone }
    val borderColor = when {
        executing -> Accent.copy(alpha = 0.55f)
        allSelectedDone -> Good.copy(alpha = 0.4f)
        else -> StrokeBright
    }
    CockpitPanel(modifier = Modifier.fillMaxWidth(), padding = PaddingValues(12.dp), borderColor = borderColor) {
        Row(verticalAlignment = Alignment.CenterVertically) {
            Column(modifier = Modifier.weight(1f)) {
                Text("动作预览", style = MaterialTheme.typography.titleMedium, color = TextPrimary)
                Text(
                    text = "${PlanFormatter.total(plan)} · 已选 ${selected.size} 步",
                    style = MaterialTheme.typography.bodySmall,
                    color = TextSecondary,
                )
            }
            when {
                executing -> StatusPill(
                    text = if (state.aiCurrentStep in plan.steps.indices) "执行中 ${state.aiCurrentStep + 1}/${plan.steps.size}" else "执行中",
                    color = Accent,
                )
                allSelectedDone -> StatusPill(text = "已完成", color = Good)
                else -> StatusPill(text = "等待确认", color = Amber)
            }
        }
        Spacer(Modifier.height(8.dp))
        plan.steps.forEachIndexed { index, step ->
            if (index > 0) HorizontalDivider(color = Stroke.copy(alpha = 0.6f), thickness = 1.dp)
            val checked = index in state.aiPlanChecked
            val done = index in state.aiPlanDone
            val current = executing && state.aiCurrentStep == index
            val shape = RoundedCornerShape(10.dp)
            val rowTint = when {
                current -> Accent.copy(alpha = 0.12f)
                else -> Color.Transparent
            }
            Row(
                modifier = Modifier
                    .fillMaxWidth()
                    .clip(shape)
                    .background(rowTint, shape)
                    .clickable(enabled = !executing) { onToggleStep(index) }
                    .semantics(mergeDescendants = true) {
                        role = Role.Checkbox
                        contentDescription = "第 ${index + 1} 步，${PlanFormatter.summary(step)}"
                        stateDescription = when {
                            current -> "执行中"
                            done -> "已完成"
                            checked -> "已选择"
                            else -> "未选择"
                        }
                    }
                    .padding(horizontal = 6.dp, vertical = 8.dp),
                verticalAlignment = Alignment.CenterVertically,
            ) {
                StepCheckBox(checked = checked, accent = if (current) Accent else if (done) Good else Accent)
                Spacer(Modifier.width(9.dp))
                Text(
                    text = "%02d".format(index + 1),
                    color = if (current) Accent else TextMuted,
                    fontFamily = FontFamily.Monospace,
                    fontWeight = FontWeight.Bold,
                    fontSize = 11.sp,
                )
                Spacer(Modifier.width(8.dp))
                Column(
                    modifier = Modifier.weight(1f).alpha(if (checked || executing) 1f else 0.45f),
                ) {
                    Text(
                        text = PlanFormatter.summary(step),
                        color = if (current) Accent else TextPrimary,
                        style = MaterialTheme.typography.bodyMedium,
                        fontWeight = if (current) FontWeight.SemiBold else FontWeight.Normal,
                    )
                }
                Spacer(Modifier.width(6.dp))
                when {
                    current -> CircularProgressIndicator(
                        modifier = Modifier.size(13.dp),
                        color = Accent,
                        strokeWidth = 2.dp,
                    )
                    done -> Text("已完成", color = Good, style = MaterialTheme.typography.labelSmall)
                    !checked -> Text("跳过", color = TextMuted, style = MaterialTheme.typography.labelSmall)
                }
            }
        }
        Spacer(Modifier.height(8.dp))
        if (executing) {
            Text(
                text = "正在执行，松手不会中断计划；点击顶部「急停」可立即停车并取消剩余步骤。",
                style = MaterialTheme.typography.labelSmall,
                color = Amber,
            )
        } else {
            Row(
                modifier = Modifier.fillMaxWidth(),
                horizontalArrangement = Arrangement.spacedBy(8.dp),
                verticalAlignment = Alignment.CenterVertically,
            ) {
                CockpitButton(
                    text = when {
                        selected.isEmpty() -> "请先勾选步骤"
                        allSelectedDone -> "再次执行已选 (${selected.size})"
                        else -> "执行已选步骤 (${selected.size})"
                    },
                    onClick = onExecutePlan,
                    enabled = selected.isNotEmpty() && !state.aiGenerating,
                    modifier = Modifier.weight(1f),
                )
                CockpitButton(
                    text = "放弃",
                    onClick = onDiscardPlan,
                    tone = ActionTone.SECONDARY,
                    enabled = !state.aiGenerating,
                )
            }
            Spacer(Modifier.height(6.dp))
            Text(
                text = "执行时会再次检查连接与实时画面（最近 3 秒内有新帧）。",
                style = MaterialTheme.typography.labelSmall,
                color = TextMuted,
            )
        }
    }
}

@Composable
private fun StepCheckBox(checked: Boolean, accent: Color) {
    val shape = RoundedCornerShape(6.dp)
    Box(
        modifier = Modifier
            .size(22.dp)
            .clip(shape)
            .background(if (checked) accent.copy(alpha = 0.18f) else Panel, shape)
            .border(1.5.dp, if (checked) accent else StrokeBright, shape),
        contentAlignment = Alignment.Center,
    ) {
        if (checked) {
            Text(
                text = "✓",
                color = accent,
                fontSize = 14.sp,
                lineHeight = 15.sp,
                fontWeight = FontWeight.Bold,
            )
        }
    }
}

@Composable
private fun Composer(
    state: AppUiState,
    onInputChange: (String) -> Unit,
    onSubmit: () -> Unit,
) {
    val focusManager = LocalFocusManager.current
    val canSend = state.aiInput.isNotBlank() && !state.aiGenerating && !state.aiExecuting
    Column(
        modifier = Modifier
            .fillMaxWidth()
            .background(Ink.copy(alpha = 0.97f))
            .padding(top = 6.dp),
    ) {
        HorizontalDivider(color = Stroke.copy(alpha = 0.7f), thickness = 1.dp)
        Row(
            modifier = Modifier.fillMaxWidth().padding(horizontal = 12.dp, vertical = 8.dp),
            verticalAlignment = Alignment.Bottom,
            horizontalArrangement = Arrangement.spacedBy(8.dp),
        ) {
            OutlinedTextField(
                value = state.aiInput,
                onValueChange = onInputChange,
                enabled = !state.aiExecuting,
                modifier = Modifier.weight(1f),
                placeholder = {
                    Text(
                        text = if (state.aiExecuting) "计划执行中，可用急停终止…" else "描述动作，例如：前进 1 秒后停车",
                        style = MaterialTheme.typography.bodyMedium,
                        maxLines = 1,
                        overflow = TextOverflow.Ellipsis,
                    )
                },
                textStyle = MaterialTheme.typography.bodyMedium.copy(color = TextPrimary),
                shape = RoundedCornerShape(16.dp),
                maxLines = 4,
                keyboardOptions = KeyboardOptions(
                    capitalization = KeyboardCapitalization.Sentences,
                    imeAction = ImeAction.Send,
                ),
                keyboardActions = KeyboardActions(
                    onSend = {
                        if (canSend) {
                            onSubmit()
                            focusManager.clearFocus()
                        }
                    },
                ),
                colors = OutlinedTextFieldDefaults.colors(
                    focusedTextColor = TextPrimary,
                    unfocusedTextColor = TextPrimary,
                    disabledTextColor = TextSecondary,
                    cursorColor = Accent,
                    focusedBorderColor = Accent.copy(alpha = 0.75f),
                    unfocusedBorderColor = StrokeBright,
                    disabledBorderColor = Stroke,
                    focusedContainerColor = Panel,
                    unfocusedContainerColor = Panel,
                    disabledContainerColor = Panel.copy(alpha = 0.6f),
                    focusedPlaceholderColor = TextMuted,
                    unfocusedPlaceholderColor = TextMuted,
                    disabledPlaceholderColor = TextMuted,
                ),
            )
            CockpitButton(
                text = when {
                    state.aiExecuting -> "执行中"
                    state.aiGenerating -> "规划中"
                    else -> "发送"
                },
                onClick = {
                    onSubmit()
                    focusManager.clearFocus()
                },
                enabled = canSend,
                modifier = Modifier.height(54.dp),
            )
        }
        Text(
            text = "「停止 / 急停 / 取消」等词在本地处理，不发送给模型。",
            style = MaterialTheme.typography.labelSmall,
            color = TextMuted,
            modifier = Modifier.padding(start = 16.dp, end = 16.dp, bottom = 6.dp),
        )
    }
}
