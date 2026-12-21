package com.carpilot.android

import android.app.Application
import android.content.Context
import android.os.SystemClock
import androidx.compose.ui.graphics.ImageBitmap
import androidx.compose.ui.graphics.asImageBitmap
import androidx.lifecycle.AndroidViewModel
import androidx.lifecycle.viewModelScope
import com.carpilot.android.core.AiConfig
import com.carpilot.android.core.AiEndpoint
import com.carpilot.android.core.AiPlan
import com.carpilot.android.core.AiPrompts
import com.carpilot.android.core.AiProvider
import com.carpilot.android.core.BatterySnapshot
import com.carpilot.android.core.DriveKey
import com.carpilot.android.core.DriveMath
import com.carpilot.android.core.DriveSpeed
import com.carpilot.android.core.DriveVector
import com.carpilot.android.core.EmergencyFilter
import com.carpilot.android.core.Joint
import com.carpilot.android.core.MoveStep
import com.carpilot.android.core.PlanFormatter
import com.carpilot.android.core.PlanValidation
import com.carpilot.android.core.PlanValidator
import com.carpilot.android.core.Pose
import com.carpilot.android.core.RosPayloads
import com.carpilot.android.core.ServoStep
import com.carpilot.android.core.StopStep
import com.carpilot.android.core.TelemetryParser
import com.carpilot.android.core.VehicleGarage
import com.carpilot.android.core.VehicleProfile
import com.carpilot.android.core.WaitStep
import com.carpilot.android.data.AiException
import com.carpilot.android.data.CameraState
import com.carpilot.android.data.MjpegCameraClient
import com.carpilot.android.data.OpenAiCompatibleClient
import com.carpilot.android.data.RosBridgeClient
import kotlin.math.roundToLong
import kotlinx.coroutines.CancellationException
import kotlinx.coroutines.CoroutineStart
import kotlinx.coroutines.Job
import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.flow.update
import kotlinx.coroutines.isActive
import kotlinx.coroutines.launch
import org.json.JSONObject

enum class LinkState { DISCONNECTED, CONNECTING, CONNECTED }

enum class DriveSource { MANUAL, AI }

data class ChatMessage(val id: Long, val role: ChatRole, val text: String)

enum class ChatRole { USER, ASSISTANT, SYSTEM }

data class AppUiState(
    val selectedTab: AppTab = AppTab.REMOTE,
    val isForeground: Boolean = true,
    // Vehicle connection
    val vehicles: List<VehicleProfile> = VehicleGarage.defaults(),
    val selectedVehicleId: String = VehicleGarage.DEFAULT_ID,
    val host: String = VehicleGarage.defaults().first().host,
    val wsPort: String = "9090",
    val cameraPort: String = "8080",
    val link: LinkState = LinkState.DISCONNECTED,
    val linkNotice: String = "未连接车辆",
    val linkError: String? = null,
    val batteryPercent: Int? = null,
    val batteryVoltage: Double? = null,
    val pose: Pose? = null,
    val cameraState: CameraState = CameraState.Idle,
    val cameraFrame: ImageBitmap? = null,
    val cameraFrameElapsedMs: Long? = null,
    // Manual control
    val speed: DriveSpeed = DriveSpeed.SLOW,
    val activeKeys: Set<DriveKey> = emptySet(),
    val driveSource: DriveSource? = null,
    val commandNotice: String? = null,
    // AI
    val aiProvider: AiProvider = AiProvider.DEEPSEEK,
    val aiBaseUrl: String = AiProvider.DEEPSEEK.defaultBaseUrl,
    val aiModel: String = AiProvider.DEEPSEEK.defaultModel,
    val aiApiKey: String = "",
    val aiAutoExecute: Boolean = false,
    val aiInput: String = "",
    val aiGenerating: Boolean = false,
    val aiError: String? = null,
    val chat: List<ChatMessage> = emptyList(),
    val aiPendingPlan: AiPlan? = null,
    val aiPlanChecked: Set<Int> = emptySet(),
    val aiPlanDone: Set<Int> = emptySet(),
    val aiExecuting: Boolean = false,
    val aiCurrentStep: Int = -1,
)

enum class AppTab(val label: String) {
    REMOTE("遥控"),
    ASSISTANT("AI 助手"),
    SETTINGS("设置"),
}

/**
 * Owns the single vehicle session. All mutable state is updated on the main thread.
 * Two independent rules protect the motors: manual and AI driving are mutually exclusive,
 * and every stop/disconnect/background path writes a zero Twist before releasing the link.
 */
class AppViewModel(application: Application) : AndroidViewModel(application) {
    data class TelemetryState(
        val link: LinkState = LinkState.DISCONNECTED,
        val linkNotice: String = "未连接车辆",
        val linkError: String? = null,
        val batteryPercent: Int? = null,
        val batteryVoltage: Double? = null,
        val pose: Pose? = null,
        val cameraState: CameraState = CameraState.Idle,
        val cameraFrame: ImageBitmap? = null,
        val cameraFrameElapsedMs: Long? = null,
    )

    private val prefs = application.getSharedPreferences(PREFS_NAME, Context.MODE_PRIVATE)
    private val _state = MutableStateFlow(loadInitialState())
    val state: StateFlow<AppUiState> = _state.asStateFlow()

    private val aiClient = OpenAiCompatibleClient()
    private var ros: RosBridgeClient? = null
    private var connectionGeneration = 0
    private var manualTickJob: Job? = null
    private var planJob: Job? = null
    private var aiRequestJob: Job? = null
    private var executionSequence = 0
    private var activeExecutionId = 0
    private var aiRequestSequence = 0
    private var activeAiRequestId = 0
    private var nextMessageId = 0L

    private val camera = MjpegCameraClient(object : MjpegCameraClient.Listener {
        override fun onCameraState(cameraState: CameraState) {
            val token = connectionGeneration
            viewModelScope.launch {
                if (token != connectionGeneration) return@launch
                _state.update { old ->
                    val clearFrame = cameraState is CameraState.Idle || cameraState is CameraState.Connecting
                    old.copy(
                        cameraState = cameraState,
                        cameraFrame = if (clearFrame) null else old.cameraFrame,
                        cameraFrameElapsedMs = if (clearFrame) null else old.cameraFrameElapsedMs,
                    )
                }
            }
        }

        override fun onCameraFrame(bitmap: android.graphics.Bitmap, timestampNanos: Long) {
            val token = connectionGeneration
            val image = bitmap.asImageBitmap()
            viewModelScope.launch {
                if (token != connectionGeneration) return@launch
                if (_state.value.link == LinkState.DISCONNECTED) return@launch
                _state.update {
                    it.copy(
                        cameraState = CameraState.Streaming,
                        cameraFrame = image,
                        cameraFrameElapsedMs = SystemClock.elapsedRealtime(),
                    )
                }
            }
        }
    })

    fun connect() {
        val s = _state.value
        val host = s.host.trim()
        val wsPort = s.wsPort.trim().toIntOrNull()
        val cameraPort = s.cameraPort.trim().toIntOrNull()
        val error = when {
            host.isEmpty() -> "请填写车辆地址"
            host.any { it.isWhitespace() } || host.contains("://") || host.contains('/') ->
                "车辆地址只填写 IP 或主机名（不带 ws://、端口或路径）"
            wsPort == null || wsPort !in 1..65535 -> "rosbridge 端口必须是 1–65535"
            cameraPort == null || cameraPort !in 1..65535 -> "画面端口必须是 1–65535"
            else -> null
        }
        if (error != null) {
            _state.update { it.copy(linkError = error) }
            return
        }
        // Release any previous session only after the new inputs are known to be valid.
        teardownConnection(
            sendStop = true,
            cancelAi = true,
            clearAiError = true,
            notice = null,
            reason = null,
            error = null,
        )
        val token = ++connectionGeneration
        val client = RosBridgeClient(
            host,
            wsPort!!,
            object : RosBridgeClient.Listener {
                override fun onBridgeOpen() {
                    viewModelScope.launch {
                        if (token != connectionGeneration) return@launch
                        _state.update {
                            it.copy(
                                link = LinkState.CONNECTED,
                                linkNotice = "车辆已连接 · 驾驶数据链路正常",
                                linkError = null,
                                commandNotice = null,
                            )
                        }
                    }
                }

                override fun onBridgeMessage(text: String) {
                    viewModelScope.launch {
                        if (token != connectionGeneration) return@launch
                        handleBridgeMessage(text)
                    }
                }

                override fun onBridgeClosed(reason: String) {
                    viewModelScope.launch {
                        if (token != connectionGeneration) return@launch
                        handleBridgeClosed(reason)
                    }
                }
            },
        )
        ros = client
        _state.update {
            it.copy(
                link = LinkState.CONNECTING,
                linkNotice = "正在连接 $host:$wsPort …",
                linkError = null,
                batteryPercent = null,
                batteryVoltage = null,
                pose = null,
                cameraState = CameraState.Connecting,
                cameraFrame = null,
                cameraFrameElapsedMs = null,
                commandNotice = "正在连接车辆…",
            )
        }
        persistSettings()
        camera.start(host, cameraPort!!)
    }

    fun disconnect() {
        val s = _state.value
        if (s.link == LinkState.DISCONNECTED && ros == null) {
            _state.update { it.copy(commandNotice = "当前没有车辆连接") }
            return
        }
        val wasOpen = ros?.isOpen == true
        teardownConnection(
            sendStop = true,
            cancelAi = true,
            clearAiError = true,
            notice = if (wasOpen) "已发送停车指令并断开车辆" else "已取消连接",
            reason = "已断开车辆连接",
            error = null,
        )
    }

    /**
     * A deliberate one-car-at-a-time switch. Any live socket is parked and closed before the
     * active profile changes; chat, AI requests and unstarted plans never cross a car boundary.
     */
    fun selectVehicle(vehicleId: String) {
        val s = _state.value
        if (vehicleId == s.selectedVehicleId) return
        val target = s.vehicles.firstOrNull { it.id == vehicleId } ?: return
        val oldName = s.vehicles.firstOrNull { it.id == s.selectedVehicleId }?.name ?: "原车辆"
        val hadLink = ros != null || s.link != LinkState.DISCONNECTED || s.cameraState !is CameraState.Idle
        val hadPlan = s.aiGenerating || s.aiExecuting || s.aiPendingPlan != null
        val wasOpen = ros?.isOpen == true
        if (hadLink || hadPlan) {
            teardownConnection(
                sendStop = true,
                cancelAi = true,
                clearAiError = true,
                notice = null,
                reason = null,
                error = null,
            )
        }
        _state.update {
            it.copy(
                selectedVehicleId = target.id,
                host = target.host,
                link = LinkState.DISCONNECTED,
                linkNotice = "已选择 ${target.name} · 尚未连接",
                linkError = null,
                commandNotice = when {
                    wasOpen -> "已切换至 ${target.name}：已先向 $oldName 发送停车并断开"
                    hadLink || hadPlan -> "已切换至 ${target.name}：上一条会话已取消"
                    else -> "已切换至 ${target.name}"
                },
                aiGenerating = false,
                aiExecuting = false,
                aiCurrentStep = -1,
                aiPendingPlan = null,
                aiPlanChecked = emptySet(),
                aiPlanDone = emptySet(),
                aiError = null,
                chat = emptyList(),
                aiInput = "",
            )
        }
        nextMessageId = 0L
        persistSettings()
    }

    private fun handleBridgeMessage(text: String) {
        val topic = runCatching { JSONObject(text).optString("topic") }.getOrNull() ?: return
        when (topic) {
            RosPayloads.ODOM_TOPIC -> TelemetryParser.parseOdom(text)?.let { pose ->
                _state.update { it.copy(pose = pose) }
            }
            RosPayloads.BATTERY_TOPIC -> TelemetryParser.parseBattery(text)?.let { battery ->
                _state.update {
                    it.copy(
                        batteryPercent = battery.percent,
                        batteryVoltage = battery.voltage,
                    )
                }
            }
        }
    }

    private fun handleBridgeClosed(reason: String) {
        val wasExecuting = _state.value.aiExecuting
        ++connectionGeneration
        activeExecutionId = 0
        planJob?.cancel()
        planJob = null
        manualTickJob?.cancel()
        manualTickJob = null
        val old = ros
        ros = null
        old?.cancel()
        camera.stop()
        _state.update {
            it.copy(
                link = LinkState.DISCONNECTED,
                linkNotice = reason,
                linkError = null,
                batteryPercent = null,
                batteryVoltage = null,
                pose = null,
                cameraState = CameraState.Idle,
                cameraFrame = null,
                cameraFrameElapsedMs = null,
                activeKeys = emptySet(),
                driveSource = null,
                aiExecuting = false,
                aiCurrentStep = -1,
                commandNotice = "车辆连接中断，已停止控制",
            )
        }
        if (wasExecuting) addChat(ChatRole.SYSTEM, "车辆连接中断，AI 计划已停止。")
    }

    private fun teardownConnection(
        sendStop: Boolean,
        cancelAi: Boolean,
        clearAiError: Boolean,
        notice: String?,
        reason: String?,
        error: String?,
    ) {
        ++connectionGeneration
        activeExecutionId = 0
        planJob?.cancel()
        planJob = null
        manualTickJob?.cancel()
        manualTickJob = null
        if (cancelAi) {
            activeAiRequestId = 0
            aiRequestJob?.cancel()
            aiRequestJob = null
        }
        val old = ros
        ros = null
        val wasOpen = old?.isOpen == true
        camera.stop()
        if (wasOpen && sendStop) old?.send(RosPayloads.stopTwist())
        if (sendStop) old?.close() else old?.cancel()
        _state.update { s ->
            s.copy(
                link = LinkState.DISCONNECTED,
                linkNotice = reason ?: s.linkNotice,
                linkError = error,
                batteryPercent = null,
                batteryVoltage = null,
                pose = null,
                activeKeys = emptySet(),
                driveSource = null,
                cameraState = CameraState.Idle,
                cameraFrame = null,
                cameraFrameElapsedMs = null,
                aiExecuting = false,
                aiCurrentStep = -1,
                aiGenerating = if (cancelAi) false else s.aiGenerating,
                aiError = if (clearAiError) null else s.aiError,
                commandNotice = notice ?: s.commandNotice,
            )
        }
    }

    // ---- Manual control ----------------------------------------------------------------

    fun pressDrive(key: DriveKey) {
        val s = _state.value
        if (s.link != LinkState.CONNECTED || ros?.isOpen != true) {
            _state.update { it.copy(commandNotice = "请先连接车辆再驾驶") }
            return
        }
        if (s.aiExecuting) {
            _state.update { it.copy(commandNotice = "AI 计划执行中；请先急停，再接管手动驾驶") }
            return
        }
        val keys = s.activeKeys + key
        _state.update {
            it.copy(activeKeys = keys, driveSource = DriveSource.MANUAL, commandNotice = null)
        }
        ensureManualTicker()
    }

    fun releaseDrive(key: DriveKey) {
        val s = _state.value
        if (key !in s.activeKeys) return
        val remaining = s.activeKeys - key
        if (remaining.isEmpty()) {
            manualTickJob?.cancel()
            manualTickJob = null
            if (s.driveSource == DriveSource.MANUAL) sendStopNow()
            _state.update {
                it.copy(activeKeys = emptySet(), driveSource = if (it.driveSource == DriveSource.MANUAL) null else it.driveSource)
            }
        } else {
            _state.update { it.copy(activeKeys = remaining) }
        }
    }

    private fun ensureManualTicker() {
        if (manualTickJob?.isActive == true) return
        val token = connectionGeneration
        manualTickJob = viewModelScope.launch {
            while (isActive) {
                val s = _state.value
                if (token != connectionGeneration || ros?.isOpen != true ||
                    s.driveSource != DriveSource.MANUAL || s.activeKeys.isEmpty()
                ) break
                ros?.send(RosPayloads.twist(DriveMath.compute(s.activeKeys, s.speed)))
                delay(100)
            }
        }
    }

    fun setSpeed(speed: DriveSpeed) {
        _state.update { it.copy(speed = speed) }
    }

    fun sendServoPreset(targets: Map<Joint, Int>, durationSec: Double = 0.8) {
        val s = _state.value
        if (s.link != LinkState.CONNECTED || ros?.isOpen != true) {
            _state.update { it.copy(commandNotice = "请先连接车辆再发送舵机指令") }
            return
        }
        if (s.aiExecuting) {
            _state.update { it.copy(commandNotice = "AI 计划执行中，暂不能手动操作舵机") }
            return
        }
        if (s.activeKeys.isNotEmpty()) {
            _state.update { it.copy(commandNotice = "请先松开方向键，再操作舵机") }
            return
        }
        val ok = runCatching { ros?.send(RosPayloads.servo(targets, durationSec)) == true }.getOrDefault(false)
        val summary = targets.entries.joinToString("、") { "${it.key.label} ${it.value}" }
        _state.update {
            it.copy(commandNotice = if (ok) "已发送：$summary" else "舵机指令发送失败，请重新连接车辆")
        }
    }

    /** Always allowed: zero Twist, revoke AI/manual ownership, discard any unstarted plan. */
    fun emergencyStop() {
        val s = _state.value
        val sent = sendStopNow()
        val hadAi = s.aiGenerating || s.aiExecuting || s.aiPendingPlan != null
        manualTickJob?.cancel()
        manualTickJob = null
        activeExecutionId = 0
        planJob?.cancel()
        planJob = null
        if (s.aiGenerating) {
            activeAiRequestId = 0
            aiRequestJob?.cancel()
            aiRequestJob = null
        }
        _state.update {
            it.copy(
                activeKeys = emptySet(),
                driveSource = null,
                aiGenerating = false,
                aiExecuting = false,
                aiCurrentStep = -1,
                aiPendingPlan = null,
                aiPlanChecked = emptySet(),
                aiPlanDone = emptySet(),
                aiError = null,
                commandNotice = if (sent) "已发送急停指令，运动已停止" else "急停：车辆未连接，停车指令未发送",
            )
        }
        if (hadAi) addChat(ChatRole.SYSTEM, "已执行急停：AI 请求或计划已取消，待确认计划已清除。")
    }

    private fun sendStopNow(): Boolean {
        val client = ros ?: return false
        return runCatching { client.isOpen && client.send(RosPayloads.stopTwist()) }.getOrDefault(false)
    }

    fun onTabSelected(tab: AppTab) {
        if (tab != AppTab.REMOTE && _state.value.driveSource == DriveSource.MANUAL) {
            manualTickJob?.cancel()
            manualTickJob = null
            sendStopNow()
            _state.update {
                it.copy(
                    activeKeys = emptySet(),
                    driveSource = null,
                    commandNotice = "已离开遥控页，手动驾驶已停止",
                )
            }
        }
        _state.update { it.copy(selectedTab = tab) }
    }

    // ---- AI planning -------------------------------------------------------------------

    fun submitAiCommand() {
        val snapshot = _state.value
        if (snapshot.aiGenerating) return
        if (snapshot.aiExecuting) {
            _state.update { it.copy(aiError = "AI 计划仍在执行，请等待结束或点击急停") }
            return
        }
        val input = snapshot.aiInput.trim()
        if (input.isEmpty()) {
            _state.update { it.copy(aiError = "请输入指令") }
            return
        }
        if (EmergencyFilter.isStopCommand(input)) {
            addChat(ChatRole.USER, input)
            _state.update { it.copy(aiInput = "", aiError = null) }
            emergencyStop()
            addChat(ChatRole.SYSTEM, "已在本地识别为停止指令，未请求大模型。")
            return
        }
        val config = AiConfig(snapshot.aiProvider, snapshot.aiBaseUrl, snapshot.aiModel, snapshot.aiApiKey)
        val configError = AiEndpoint.validate(config)
        if (configError != null) {
            _state.update { it.copy(aiError = configError) }
            return
        }
        val requestId = ++aiRequestSequence
        activeAiRequestId = requestId
        val token = connectionGeneration
        val userMessage = ChatMessage(nextMessageId++, ChatRole.USER, input)
        _state.update {
            it.copy(
                aiInput = "",
                aiGenerating = true,
                aiError = null,
                aiPendingPlan = null,
                aiPlanChecked = emptySet(),
                aiPlanDone = emptySet(),
                aiCurrentStep = -1,
                chat = appendMessage(it.chat, userMessage),
            )
        }
        val systemPrompt = AiPrompts.SYSTEM_PROMPT
        val userPrompt = AiPrompts.userPrompt(
            command = input,
            connected = token == connectionGeneration && _state.value.link == LinkState.CONNECTED,
            battery = if (snapshot.batteryPercent != null || snapshot.batteryVoltage != null) {
                BatterySnapshot(snapshot.batteryPercent, snapshot.batteryVoltage)
            } else {
                null
            },
            pose = snapshot.pose,
        )
        val job = viewModelScope.launch(start = CoroutineStart.LAZY) {
            var autoPlan: AiPlan? = null
            try {
                val raw = aiClient.complete(config, systemPrompt, userPrompt)
                if (!isActive || activeAiRequestId != requestId) return@launch
                when (val result = PlanValidator.validate(PlanValidator.extractJson(raw))) {
                    is PlanValidation.Valid -> {
                        val plan = result.plan
                        _state.update {
                            if (activeAiRequestId != requestId) it else it.copy(
                                aiGenerating = false,
                                aiPendingPlan = plan,
                                aiPlanChecked = plan.steps.indices.toSet(),
                                aiPlanDone = emptySet(),
                                aiCurrentStep = -1,
                                aiError = null,
                                chat = appendMessage(
                                    it.chat,
                                    ChatMessage(nextMessageId++, ChatRole.ASSISTANT, plan.response),
                                ),
                            )
                        }
                        if (_state.value.aiAutoExecute && plan.steps.isNotEmpty()) autoPlan = plan
                    }
                    is PlanValidation.Invalid -> {
                        val error = "模型计划未通过安全校验：${result.reason}"
                        _state.update {
                            if (activeAiRequestId != requestId) it else it.copy(
                                aiGenerating = false,
                                aiPendingPlan = null,
                                aiPlanChecked = emptySet(),
                                aiError = error,
                                chat = appendMessage(it.chat, ChatMessage(nextMessageId++, ChatRole.SYSTEM, "$error。计划未执行。")),
                            )
                        }
                    }
                }
            } catch (e: CancellationException) {
                throw e
            } catch (e: AiException) {
                if (isActive && activeAiRequestId == requestId) {
                    val error = e.message ?: "模型请求失败"
                    _state.update {
                        it.copy(
                            aiGenerating = false,
                            aiError = error,
                            chat = appendMessage(it.chat, ChatMessage(nextMessageId++, ChatRole.SYSTEM, "生成失败：$error")),
                        )
                    }
                }
            } catch (e: Exception) {
                if (isActive && activeAiRequestId == requestId) {
                    val error = "模型请求发生异常，请稍后重试"
                    _state.update {
                        it.copy(
                            aiGenerating = false,
                            aiError = error,
                            chat = appendMessage(it.chat, ChatMessage(nextMessageId++, ChatRole.SYSTEM, error)),
                        )
                    }
                }
            } finally {
                if (activeAiRequestId == requestId) {
                    activeAiRequestId = 0
                    aiRequestJob = null
                    if (_state.value.aiGenerating) {
                        _state.update { it.copy(aiGenerating = false) }
                    }
                }
            }
            if (autoPlan != null && activeAiRequestId == 0) startPlanExecution()
        }
        aiRequestJob = job
        job.start()
    }

    fun updateAiInput(value: String) {
        _state.update { it.copy(aiInput = value.take(1000), aiError = if (it.aiError != null) null else it.aiError) }
    }

    fun togglePlanStep(index: Int) {
        val s = _state.value
        if (s.aiExecuting || s.aiGenerating) return
        if (s.aiPendingPlan == null || index !in s.aiPendingPlan.steps.indices) return
        _state.update {
            it.copy(aiPlanChecked = if (index in it.aiPlanChecked) it.aiPlanChecked - index else it.aiPlanChecked + index, aiError = null)
        }
    }

    fun discardPendingPlan() {
        if (_state.value.aiExecuting) {
            _state.update { it.copy(aiError = "计划正在执行，请先点击急停") }
            return
        }
        if (_state.value.aiGenerating) return
        _state.update { it.copy(aiPendingPlan = null, aiPlanChecked = emptySet(), aiPlanDone = emptySet(), aiError = null) }
    }

    fun executeCheckedPlan() {
        startPlanExecution()
    }

    private fun startPlanExecution() {
        val s = _state.value
        val plan = s.aiPendingPlan ?: return
        if (s.aiExecuting || s.aiGenerating) return
        val selected = plan.steps.indices.filter { it in s.aiPlanChecked }
        if (selected.isEmpty()) {
            _state.update { it.copy(aiError = "请至少勾选一个要执行的步骤") }
            return
        }
        val client = ros
        if (s.link != LinkState.CONNECTED || client?.isOpen != true) {
            _state.update { it.copy(aiError = "执行前需要先连接车辆（rosbridge）") }
            return
        }
        if (!isCameraFresh(s)) {
            _state.update { it.copy(aiError = "执行前需要实时画面正常（ROS 已连接且最近 3 秒内收到画面）") }
            return
        }
        if (s.activeKeys.isNotEmpty()) {
            _state.update { it.copy(aiError = "手动驾驶中，请松开方向键后再执行 AI 计划") }
            return
        }
        val token = connectionGeneration
        val id = ++executionSequence
        activeExecutionId = id
        _state.update {
            it.copy(
                aiError = null,
                aiExecuting = true,
                aiCurrentStep = -1,
                aiPlanDone = emptySet(),
                driveSource = DriveSource.AI,
                commandNotice = "AI 正在执行计划…",
            )
        }
        val job = viewModelScope.launch(start = CoroutineStart.LAZY) {
            try {
                for ((index, step) in plan.steps.withIndex()) {
                    if (index !in selected) continue
                    ensureExecutionAllowed(client, token, id)
                    _state.update { if (activeExecutionId == id) it.copy(aiCurrentStep = index) else it }
                    when (step) {
                        is MoveStep -> {
                            val totalMs = (step.durationSec * 1000.0).roundToLong().coerceAtLeast(1L)
                            val started = SystemClock.elapsedRealtime()
                            while (true) {
                                ensureExecutionAllowed(client, token, id)
                                val elapsed = SystemClock.elapsedRealtime() - started
                                if (elapsed >= totalMs) break
                                if (!client.send(RosPayloads.twist(DriveVector(step.vx, step.vy, step.wz)))) {
                                    throw PlanExecutionException("车辆连接已断开")
                                }
                                delay(minOf(100L, totalMs - elapsed))
                            }
                            if (activeExecutionId != id) return@launch
                            client.send(RosPayloads.stopTwist())
                        }
                        is WaitStep -> {
                            val totalMs = (step.durationSec * 1000.0).roundToLong().coerceAtLeast(1L)
                            val started = SystemClock.elapsedRealtime()
                            while (true) {
                                ensureExecutionAllowed(client, token, id)
                                val elapsed = SystemClock.elapsedRealtime() - started
                                if (elapsed >= totalMs) break
                                if (!client.send(RosPayloads.stopTwist())) {
                                    throw PlanExecutionException("车辆连接已断开")
                                }
                                delay(minOf(100L, totalMs - elapsed))
                            }
                        }
                        is ServoStep -> {
                            if (!client.send(RosPayloads.servo(step.targets, step.durationSec))) {
                                throw PlanExecutionException("舵机指令发送失败")
                            }
                            val totalMs = (step.durationSec * 1000.0).roundToLong().coerceAtLeast(1L)
                            val started = SystemClock.elapsedRealtime()
                            while (true) {
                                if (activeExecutionId != id) return@launch
                                ensureExecutionAllowed(client, token, id)
                                val elapsed = SystemClock.elapsedRealtime() - started
                                if (elapsed >= totalMs) break
                                delay(minOf(100L, totalMs - elapsed))
                            }
                        }
                        StopStep -> {
                            if (!client.send(RosPayloads.stopTwist())) {
                                throw PlanExecutionException("停车指令发送失败")
                            }
                        }
                    }
                    if (activeExecutionId != id) return@launch
                    // Parking at every boundary guarantees no residual motion before a servo or wait.
                    client.send(RosPayloads.stopTwist())
                    _state.update { current ->
                        if (activeExecutionId == id) current.copy(aiPlanDone = current.aiPlanDone + index) else current
                    }
                }
                if (activeExecutionId != id) return@launch
                client.send(RosPayloads.stopTwist())
                activeExecutionId = 0
                planJob = null
                _state.update {
                    it.copy(
                        aiExecuting = false,
                        aiCurrentStep = -1,
                        driveSource = null,
                        commandNotice = "AI 计划执行完成，已自动停车",
                        aiError = null,
                    )
                }
                addChat(ChatRole.SYSTEM, "计划执行完成（${selected.size} 步），已自动发送停车指令。")
            } catch (e: PlanExecutionException) {
                if (activeExecutionId == id) {
                    if (token == connectionGeneration && client.isOpen) client.send(RosPayloads.stopTwist())
                    activeExecutionId = 0
                    planJob = null
                    _state.update {
                        it.copy(
                            aiExecuting = false,
                            aiCurrentStep = -1,
                            driveSource = null,
                            commandNotice = "AI 计划已停止：${e.message}",
                            aiError = "计划执行中断：${e.message}",
                        )
                    }
                    addChat(ChatRole.SYSTEM, "计划执行中断：${e.message}。已发送停车指令。")
                }
            } catch (e: CancellationException) {
                throw e
            } catch (e: Exception) {
                if (activeExecutionId == id) {
                    if (token == connectionGeneration && client.isOpen) client.send(RosPayloads.stopTwist())
                    activeExecutionId = 0
                    planJob = null
                    _state.update {
                        it.copy(
                            aiExecuting = false,
                            aiCurrentStep = -1,
                            driveSource = null,
                            commandNotice = "AI 计划执行异常，已停车",
                            aiError = "计划执行异常，已发送停车指令",
                        )
                    }
                    addChat(ChatRole.SYSTEM, "计划执行异常，已发送停车指令。")
                }
            } finally {
                if (activeExecutionId == id) {
                    if (token == connectionGeneration && client.isOpen) client.send(RosPayloads.stopTwist())
                    activeExecutionId = 0
                    planJob = null
                    _state.update {
                        it.copy(
                            aiExecuting = false,
                            aiCurrentStep = -1,
                            driveSource = null,
                            commandNotice = "AI 计划已取消，已发送停车指令",
                        )
                    }
                }
            }
        }
        planJob = job
        job.start()
    }

    private fun isCameraFresh(s: AppUiState): Boolean {
        val receivedAt = s.cameraFrameElapsedMs ?: return false
        return s.cameraState == CameraState.Streaming &&
            s.cameraFrame != null &&
            SystemClock.elapsedRealtime() - receivedAt <= 3000L
    }

    private fun ensureExecutionAllowed(client: RosBridgeClient, token: Int, id: Int) {
        if (activeExecutionId != id || token != connectionGeneration || !client.isOpen) {
            throw PlanExecutionException("车辆连接已断开")
        }
        if (!isCameraFresh(_state.value)) {
            throw PlanExecutionException("实时画面超过 3 秒未更新")
        }
    }

    private class PlanExecutionException(message: String) : Exception(message)

    // ---- Settings ----------------------------------------------------------------------

    fun updateHost(value: String) {
        val host = value.take(VehicleGarage.MAX_HOST_LENGTH)
        _state.update { s ->
            s.copy(
                host = host,
                vehicles = VehicleGarage.updateHost(s.vehicles, s.selectedVehicleId, host),
                linkError = null,
            )
        }
        persistSettings()
    }
    fun updateWsPort(value: String) = updateSetting("wsPort", value.filter { c -> c.isDigit() }.take(5)) { it.copy(wsPort = value.filter { c -> c.isDigit() }.take(5), linkError = null) }
    fun updateCameraPort(value: String) = updateSetting("cameraPort", value.filter { c -> c.isDigit() }.take(5)) { it.copy(cameraPort = value.filter { c -> c.isDigit() }.take(5), linkError = null) }

    private inline fun updateSetting(key: String, value: String, crossinline transform: (AppUiState) -> AppUiState) {
        _state.update(transform)
        prefs.edit().putString(key, value).apply()
    }

    fun updateAiProvider(provider: AiProvider) {
        _state.update {
            it.copy(
                aiProvider = provider,
                aiBaseUrl = provider.defaultBaseUrl,
                aiModel = provider.defaultModel,
                aiApiKey = "",
                aiError = null,
            )
        }
        persistSettings()
    }

    fun updateAiBaseUrl(value: String) {
        _state.update { it.copy(aiBaseUrl = value.take(300), aiError = null) }
        persistSettings()
    }

    fun updateAiModel(value: String) {
        _state.update { it.copy(aiModel = value.take(120), aiError = null) }
        persistSettings()
    }

    fun updateAiKey(value: String) {
        // Deliberately never passed to SharedPreferences, logs or saved state.
        _state.update { it.copy(aiApiKey = value.take(500), aiError = null) }
    }

    fun updateAiAutoExecute(enabled: Boolean) {
        _state.update { it.copy(aiAutoExecute = enabled) }
        persistSettings()
    }

    private fun persistSettings() {
        val s = _state.value
        val editor = prefs.edit()
            .putString("host", s.host)
            .putString("vehicle_selected", s.selectedVehicleId)
            .putString("wsPort", s.wsPort)
            .putString("cameraPort", s.cameraPort)
            .putString("aiProvider", s.aiProvider.name)
            .putString("aiBaseUrl", s.aiBaseUrl)
            .putString("aiModel", s.aiModel)
            .putBoolean("aiAutoExecute", s.aiAutoExecute)
        s.vehicles.forEach { vehicle ->
            editor.putString("vehicle_host_${vehicle.id}", vehicle.host)
        }
        editor.apply()
    }

    private fun loadInitialState(): AppUiState {
        val provider = AiProvider.entries.firstOrNull { it.name == prefs.getString("aiProvider", null) } ?: AiProvider.DEEPSEEK
        val garage = VehicleGarage.restore(
            savedHosts = VehicleGarage.presets.associate { preset ->
                preset.id to prefs.getString("vehicle_host_${preset.id}", null)
            },
            legacyHost = prefs.getString("host", null)?.takeIf { it.isNotBlank() },
            savedSelectedId = prefs.getString("vehicle_selected", null),
        )
        return AppUiState(
            vehicles = garage.profiles,
            selectedVehicleId = garage.selectedId,
            host = garage.selectedHost,
            wsPort = prefs.getString("wsPort", null)?.takeIf { it.isNotBlank() } ?: "9090",
            cameraPort = prefs.getString("cameraPort", null)?.takeIf { it.isNotBlank() } ?: "8080",
            aiProvider = provider,
            aiBaseUrl = prefs.getString("aiBaseUrl", null) ?: provider.defaultBaseUrl,
            aiModel = prefs.getString("aiModel", null) ?: provider.defaultModel,
            aiAutoExecute = prefs.getBoolean("aiAutoExecute", false),
        )
    }

    // ---- Lifecycle and messages --------------------------------------------------------

    fun onAppForegrounded() {
        if (_state.value.isForeground) return
        _state.update { it.copy(isForeground = true) }
    }

    fun onAppBackgrounded() {
        if (!_state.value.isForeground) return
        _state.update { it.copy(isForeground = false) }
        val hadConnection = ros != null || _state.value.cameraState !is CameraState.Idle
        val wasGenerating = _state.value.aiGenerating
        teardownConnection(
            sendStop = true,
            cancelAi = true,
            clearAiError = true,
            notice = if (hadConnection) "应用已进入后台：已自动停车并断开连接" else if (wasGenerating) "应用已进入后台：AI 请求已取消" else null,
            reason = "应用在后台，连接已断开",
            error = null,
        )
    }

    private fun appendMessage(messages: List<ChatMessage>, message: ChatMessage): List<ChatMessage> =
        (messages + message).takeLast(60)

    private fun addChat(role: ChatRole, text: String) {
        _state.update {
            it.copy(chat = appendMessage(it.chat, ChatMessage(nextMessageId++, role, text.take(2500))))
        }
    }

    override fun onCleared() {
        activeExecutionId = 0
        activeAiRequestId = 0
        manualTickJob?.cancel()
        planJob?.cancel()
        aiRequestJob?.cancel()
        val old = ros
        ros = null
        if (old?.isOpen == true) {
            old.send(RosPayloads.stopTwist())
            old.close()
        } else {
            old?.cancel()
        }
        camera.shutdown()
        super.onCleared()
    }

    private companion object {
        const val PREFS_NAME = "carpilot_settings_v1"
    }
}
