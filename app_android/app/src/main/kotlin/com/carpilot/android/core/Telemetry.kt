package com.carpilot.android.core

import org.json.JSONObject
import kotlin.math.atan2

data class Pose(val x: Double, val y: Double, val yawDegrees: Double)
data class BatterySnapshot(val percent: Int?, val voltage: Double?)

/** Parses the two telemetry topics subscribed to on the rosbridge socket. */
object TelemetryParser {
    fun parseOdom(text: String): Pose? = runCatching {
        val pose = JSONObject(text).getJSONObject("msg").getJSONObject("pose").getJSONObject("pose")
        val p = pose.getJSONObject("position")
        val q = pose.getJSONObject("orientation")
        val siny = 2.0 * (q.getDouble("w") * q.getDouble("z") + q.getDouble("x") * q.getDouble("y"))
        val cosy = 1.0 - 2.0 * (q.getDouble("y") * q.getDouble("y") + q.getDouble("z") * q.getDouble("z"))
        val yaw = Math.toDegrees(atan2(siny, cosy))
        val x = p.getDouble("x")
        val y = p.getDouble("y")
        if (!x.isFinite() || !y.isFinite() || !yaw.isFinite()) null else Pose(x, y, yaw)
    }.getOrNull()

    /**
     * Both reference cars publish voltage only: car A0857935 uses Float32 `data` in mV,
     * while car 10CCA58E uses `voltage`. The desktop app also tolerates raw volts (<=100).
     * Battery percentage is not present on this topic, so it stays null instead of being invented.
     */
    fun parseBattery(text: String): BatterySnapshot? = runCatching {
        val message = JSONObject(text).getJSONObject("msg")
        val raw = when {
            message.has("voltage") && !message.isNull("voltage") -> message.get("voltage")
            message.has("data") && !message.isNull("data") -> message.get("data")
            else -> null
        }
        if (raw !is Number) return null
        val value = raw.toDouble()
        if (!value.isFinite() || value <= 0.0) return null
        BatterySnapshot(percent = null, voltage = if (value > 100.0) value / 1000.0 else value)
    }.getOrNull()
}
