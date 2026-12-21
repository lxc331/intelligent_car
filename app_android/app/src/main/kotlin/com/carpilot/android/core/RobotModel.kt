package com.carpilot.android.core

/** A servo channel exposed by the reference car controller. Positions use controller units. */
enum class Joint(val key: String, val label: String, val min: Int, val max: Int) {
    PITCH("pitch", "云台俯仰", 1150, 2250),
    YAW("yaw", "云台水平", 650, 2350),
    ARM("arm", "升降臂", 1200, 2000),
    GRIPPER("gripper", "夹爪", 1500, 2000),
}

enum class DriveSpeed(val label: String, val metersPerSecond: Double) {
    SLOW("慢", 0.06),
    MEDIUM("中", 0.10),
    FAST("快", 0.15),
}

enum class DriveKey { FORWARD, BACKWARD, TURN_LEFT, TURN_RIGHT, STRAFE_LEFT, STRAFE_RIGHT }

data class DriveVector(val vx: Double, val vy: Double, val wz: Double) {
    val isStop: Boolean get() = vx == 0.0 && vy == 0.0 && wz == 0.0
}

/** Pure control mapping shared by the on-screen stick and unit tests. */
object DriveMath {
    const val TURN_SPEED_RAD_PER_SEC = 0.40

    fun compute(keys: Set<DriveKey>, speed: DriveSpeed): DriveVector {
        val forward = (if (DriveKey.FORWARD in keys) 1 else 0) - (if (DriveKey.BACKWARD in keys) 1 else 0)
        val strafe = (if (DriveKey.STRAFE_LEFT in keys) 1 else 0) - (if (DriveKey.STRAFE_RIGHT in keys) 1 else 0)
        val turn = (if (DriveKey.TURN_LEFT in keys) 1 else 0) - (if (DriveKey.TURN_RIGHT in keys) 1 else 0)
        val magnitude = kotlin.math.hypot(forward.toDouble(), strafe.toDouble())
        val scale = if (magnitude > 1.0) magnitude else 1.0
        return DriveVector(
            vx = forward / scale * speed.metersPerSecond,
            vy = strafe / scale * speed.metersPerSecond,
            wz = turn * TURN_SPEED_RAD_PER_SEC,
        )
    }
}

/** Local, zero-network handling for requests that only mean "stop right now". */
object EmergencyFilter {
    private val phrases = setOf(
        "停", "停止", "停车", "停下", "停下吧", "急停", "紧急停止", "立刻停", "立即停",
        "立刻停止", "立即停止", "马上停止", "刹车", "取消", "取消动作", "stop", "halt", "cancel",
    )

    fun isStopCommand(input: String): Boolean {
        val normalized = input.filter { it.isLetterOrDigit() }.lowercase()
        return normalized in phrases
    }
}
