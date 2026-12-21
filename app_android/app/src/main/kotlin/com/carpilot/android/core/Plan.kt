package com.carpilot.android.core

/** Bounded, typed movement steps. Nothing from a model response becomes a command before validation. */
sealed interface PlanStep {
    val durationSec: Double
}

data class MoveStep(
    val vx: Double,
    val vy: Double,
    val wz: Double,
    override val durationSec: Double,
) : PlanStep

data class ServoStep(
    val targets: Map<Joint, Int>,
    override val durationSec: Double,
) : PlanStep

data class WaitStep(override val durationSec: Double) : PlanStep

data object StopStep : PlanStep {
    override val durationSec: Double = 0.0
}

data class AiPlan(val steps: List<PlanStep>, val response: String) {
    val durationSec: Double get() = steps.sumOf { it.durationSec }
}

sealed interface PlanValidation {
    data class Valid(val plan: AiPlan) : PlanValidation
    data class Invalid(val reason: String) : PlanValidation
}

object PlanValidator {
    const val MAX_STEPS = 16
    const val MAX_STEP_SECONDS = 30.0
    const val MAX_PLAN_SECONDS = 120.0
    const val MAX_LINEAR_SPEED = 0.15
    const val MAX_ANGULAR_SPEED = 0.40
    const val MAX_SERVO_SECONDS = 10.0
    private const val EPSILON = 1e-9

    fun validate(json: String): PlanValidation {
        val root = try {
            StrictJson.parse(json)
        } catch (e: JsonParseException) {
            return PlanValidation.Invalid(e.message ?: "JSON 无法解析")
        }
        return try {
            PlanValidation.Valid(parseRoot(root))
        } catch (e: InvalidPlan) {
            PlanValidation.Invalid(e.message ?: "动作计划不合法")
        }
    }

    /** Some compatible gateways wrap JSON in a markdown fence despite the prompt. Only that fence is stripped. */
    fun extractJson(content: String): String {
        val trimmed = content.trim()
        if (!trimmed.startsWith("```")) return trimmed
        val firstLineEnd = trimmed.indexOf('\n')
        if (firstLineEnd < 0 || !trimmed.endsWith("```")) return trimmed
        val header = trimmed.substring(0, firstLineEnd).trim().lowercase()
        if (header != "```" && header != "```json") return trimmed
        return trimmed.substring(firstLineEnd + 1, trimmed.length - 3).trim()
    }

    private fun parseRoot(root: JsonValue): AiPlan {
        if (root !is JsonObject) fail("动作计划必须是 JSON 对象")
        root.only(setOf("actions", "response"))
        val actionsValue = root.fields["actions"] ?: fail("缺少 actions")
        val responseValue = root.fields["response"] ?: fail("缺少 response")
        if (actionsValue !is JsonArray) fail("actions 必须是数组")
        if (actionsValue.values.size > MAX_STEPS) fail("动作步数不能超过 $MAX_STEPS 步")
        if (responseValue !is JsonString || responseValue.value.isBlank()) fail("response 必须是非空字符串")
        if (responseValue.value.length > 2000) fail("response 超过 2000 字")

        var total = 0.0
        val steps = actionsValue.values.mapIndexed { index, value ->
            val step = parseStep(value, index + 1)
            total += step.durationSec
            if (total > MAX_PLAN_SECONDS + EPSILON) fail("计划总时长不能超过 ${MAX_PLAN_SECONDS.toInt()} 秒")
            step
        }
        return AiPlan(steps, responseValue.value.trim())
    }

    private fun parseStep(value: JsonValue, index: Int): PlanStep {
        if (value !is JsonObject) fail("第 $index 步必须是对象")
        val typeValue = value.fields["type"] ?: fail("第 $index 步缺少 type")
        if (typeValue !is JsonString) fail("第 $index 步 type 必须是字符串")
        return when (val type = typeValue.value) {
            "move" -> {
                value.only(setOf("type", "vx", "vy", "wz", "seconds"))
                val vx = value.numberOrZero("vx", index)
                val vy = value.numberOrZero("vy", index)
                val wz = value.numberOrZero("wz", index)
                val seconds = value.requiredNumber("seconds", index)
                if (seconds <= 0.0 || seconds > MAX_STEP_SECONDS + EPSILON) {
                    fail("第 $index 步 seconds 必须在 0–${MAX_STEP_SECONDS.toInt()} 秒之间")
                }
                val linear = kotlin.math.hypot(vx, vy)
                if (linear > MAX_LINEAR_SPEED + EPSILON) fail("第 $index 步平移合成速度超过 $MAX_LINEAR_SPEED m/s")
                if (kotlin.math.abs(wz) > MAX_ANGULAR_SPEED + EPSILON) fail("第 $index 步角速度超过 $MAX_ANGULAR_SPEED rad/s")
                if (linear <= EPSILON && kotlin.math.abs(wz) <= EPSILON) fail("第 $index 步 move 至少需要一个非零速度")
                MoveStep(vx, vy, wz, seconds)
            }
            "servo" -> {
                value.only(setOf("type", "targets", "duration"))
                val rawTargets = value.fields["targets"] ?: fail("第 $index 步缺少 targets")
                if (rawTargets !is JsonObject || rawTargets.fields.isEmpty()) fail("第 $index 步 targets 必须是非空对象")
                if (rawTargets.fields.size > Joint.entries.size) fail("第 $index 步 targets 数量过多")
                val targets = LinkedHashMap<Joint, Int>()
                rawTargets.fields.forEach { (key, raw) ->
                    val joint = Joint.entries.firstOrNull { it.key == key } ?: fail("第 $index 步未知舵机：$key")
                    if (raw !is JsonNumber) fail("第 $index 步 $key 位置必须是整数")
                    val position = raw.asIntOrNull() ?: fail("第 $index 步 $key 位置必须是整数")
                    if (position !in joint.min..joint.max) {
                        fail("第 $index 步 ${joint.label} 超出安全范围 ${joint.min}–${joint.max}")
                    }
                    targets[joint] = position
                }
                val duration = if ("duration" in value.fields) value.requiredNumber("duration", index) else 0.8
                if (duration < 0.1 - EPSILON || duration > MAX_SERVO_SECONDS + EPSILON) {
                    fail("第 $index 步舵机 duration 必须在 0.1–${MAX_SERVO_SECONDS.toInt()} 秒之间")
                }
                ServoStep(targets, duration)
            }
            "wait" -> {
                value.only(setOf("type", "seconds"))
                val seconds = value.requiredNumber("seconds", index)
                if (seconds <= 0.0 || seconds > MAX_STEP_SECONDS + EPSILON) {
                    fail("第 $index 步等待时间必须在 0–${MAX_STEP_SECONDS.toInt()} 秒之间")
                }
                WaitStep(seconds)
            }
            "stop" -> {
                value.only(setOf("type"))
                StopStep
            }
            else -> fail("第 $index 步不支持的动作类型：$type")
        }
    }

    private fun JsonObject.only(allowed: Set<String>) {
        val unknown = fields.keys - allowed
        if (unknown.isNotEmpty()) fail("包含不支持的字段：${unknown.joinToString()}")
    }

    private fun JsonObject.requiredNumber(key: String, index: Int): Double {
        val value = fields[key] ?: fail("第 $index 步缺少 $key")
        if (value !is JsonNumber) fail("第 $index 步 $key 必须是数字")
        return value.asDouble()
    }

    private fun JsonObject.numberOrZero(key: String, index: Int): Double =
        if (key in fields) requiredNumber(key, index) else 0.0

    private fun fail(message: String): Nothing = throw InvalidPlan(message)

    private class InvalidPlan(message: String) : Exception(message)
}

/** Human-readable, non-executable preview shown to confirm what a plan will do. */
object PlanFormatter {
    fun summary(step: PlanStep): String = when (step) {
        is MoveStep -> {
            val parts = buildList {
                if (step.vx != 0.0) add((if (step.vx > 0) "前进" else "后退") + " ${fmt(kotlin.math.abs(step.vx), 3)} m/s")
                if (step.vy != 0.0) add((if (step.vy > 0) "左移" else "右移") + " ${fmt(kotlin.math.abs(step.vy), 3)} m/s")
                if (step.wz != 0.0) add((if (step.wz > 0) "左转" else "右转") + " ${fmt(kotlin.math.abs(step.wz), 2)} rad/s")
            }
            val detail = buildList {
                val distance = kotlin.math.hypot(step.vx, step.vy) * step.durationSec
                if (distance > 0.0) add("约 ${fmt(distance, 2)} m")
                if (step.wz != 0.0) add("约 ${fmt(kotlin.math.abs(step.wz) * step.durationSec * 180 / Math.PI, 0)}°")
            }.joinToString("，")
            "${parts.joinToString(" + ")} · ${fmt(step.durationSec, 1)} s" + if (detail.isNotEmpty()) "（$detail）" else ""
        }
        is ServoStep -> step.targets.entries.joinToString(" · ") { (joint, position) ->
            "${joint.label} → $position"
        } + "（${fmt(step.durationSec, 1)} s）"
        is WaitStep -> "原地等待 ${fmt(step.durationSec, 1)} s"
        StopStep -> "立即停车"
    }

    fun transport(step: PlanStep): String = when (step) {
        is MoveStep -> "move"
        is ServoStep -> "servo"
        is WaitStep -> "wait"
        StopStep -> "stop"
    }

    fun total(plan: AiPlan): String = "共 ${plan.steps.size} 步 · 约 ${fmt(plan.durationSec, 1)} s"

    private fun fmt(value: Double, digits: Int): String = java.lang.String.format(java.util.Locale.US, "%.${digits}f", value)
}
