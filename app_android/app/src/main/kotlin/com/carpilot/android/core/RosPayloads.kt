package com.carpilot.android.core

import java.util.Locale

/** rosbridge v2 JSON payloads, kept pure so they can be asserted byte-for-byte in tests. */
object RosPayloads {
    const val TWIST_TOPIC = "/controller/cmd_vel"
    const val SERVO_TOPIC = "/ros_robot_controller/pwm_servo/set_state"
    const val ODOM_TOPIC = "/odom"
    const val BATTERY_TOPIC = "/ros_robot_controller/battery"

    private fun number(value: Double): String = String.format(Locale.US, "%.6f", value)

    fun subscribe(topic: String, throttleMs: Int): String =
        """{"op":"subscribe","id":"sub:${escape(topic)}","topic":"${escape(topic)}","throttle_rate":$throttleMs}"""

    fun unsubscribe(topic: String): String =
        """{"op":"unsubscribe","id":"sub:${escape(topic)}","topic":"${escape(topic)}"}"""

    fun twist(vector: DriveVector): String =
        """{"op":"publish","topic":"$TWIST_TOPIC","msg":{"linear":{"x":${number(vector.vx)},"y":${number(vector.vy)},"z":0.0},"angular":{"x":0.0,"y":0.0,"z":${number(vector.wz)}}}}"""

    fun stopTwist(): String = twist(DriveVector(0.0, 0.0, 0.0))

    fun servo(targets: Map<Joint, Int>, durationSec: Double): String {
        require(targets.isNotEmpty()) { "At least one servo target is required" }
        targets.forEach { (joint, position) ->
            require(position in joint.min..joint.max) { "${joint.label} out of range" }
        }
        require(durationSec in 0.1..10.0) { "Servo duration out of range" }
        val state = targets.entries.joinToString(",") { (joint, position) ->
            val id = when (joint) {
                Joint.PITCH -> 1
                Joint.YAW -> 2
                Joint.ARM -> 3
                Joint.GRIPPER -> 4
            }
            """{"id":[$id],"position":[$position],"offset":[0]}"""
        }
        return """{"op":"publish","topic":"$SERVO_TOPIC","msg":{"duration":${number(durationSec)},"state":[$state]}}"""
    }

    private fun escape(value: String): String = buildString {
        value.forEach { c ->
            when (c) {
                '\\' -> append("\\\\")
                '"' -> append("\\\"")
                '\n' -> append("\\n")
                '\r' -> append("\\r")
                '\t' -> append("\\t")
                else -> append(c)
            }
        }
    }
}
