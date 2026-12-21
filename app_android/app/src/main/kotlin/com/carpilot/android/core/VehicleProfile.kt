package com.carpilot.android.core

/**
 * Display-only vehicle metadata. Motion, servo and network limits stay in the shared control
 * layer until a per-vehicle calibration is verified on the real chassis.
 */
data class VehiclePreset(
    val id: String,
    val name: String,
    val role: String,
    val networkHint: String,
    val defaultHost: String,
)

data class VehicleProfile(
    val id: String,
    val name: String,
    val role: String,
    val networkHint: String,
    val host: String,
)

data class RestoredGarage(
    val profiles: List<VehicleProfile>,
    val selectedId: String,
    val selectedHost: String,
)

/** Pure, preference-agnostic catalog and state transitions for the four-car Android showcase. */
object VehicleGarage {
    const val DEFAULT_ID = "car_1"

    val presets: List<VehiclePreset> = listOf(
        VehiclePreset(
            id = "car_1",
            name = "1 号车",
            role = "长路线 · 物流运输",
            networkHint = "新车 · 有线默认 192.168.150.3；热点 / STA 地址以实车为准",
            defaultHost = "192.168.150.3",
        ),
        VehiclePreset(
            id = "car_2",
            name = "2 号车",
            role = "长路线 · 物流运输",
            networkHint = "新车 · 有线默认 192.168.150.2；热点 / STA 地址以实车为准",
            defaultHost = "192.168.150.2",
        ),
        VehiclePreset(
            id = "car_3",
            name = "3 号车",
            role = "小圈巡航 · 信号灯停车",
            networkHint = "旧车 · 仓库未提供地址，连接前请按现场网络填写",
            defaultHost = "",
        ),
        VehiclePreset(
            id = "car_4",
            name = "4 号车",
            role = "小圈巡航 · 违章抓拍",
            networkHint = "旧车 · 仓库未提供地址，连接前请按现场网络填写",
            defaultHost = "",
        ),
    )

    fun defaults(): List<VehicleProfile> = presets.map { it.toProfile(it.defaultHost) }

    /**
     * Restores saved per-car hosts. The first upgrade from the single-car prototype has no
     * `vehicle_host_*` keys, so its legacy `host` is applied to the selected car exactly once.
     */
    fun restore(
        savedHosts: Map<String, String?>,
        legacyHost: String?,
        savedSelectedId: String?,
    ): RestoredGarage {
        val selected = presets.firstOrNull { it.id == savedSelectedId } ?: presets.first()
        val profiles = presets.map { preset ->
            val explicit = savedHosts[preset.id]
            val host = when {
                explicit != null -> explicit
                preset.id == selected.id && legacyHost != null -> legacyHost
                else -> preset.defaultHost
            }
            preset.toProfile(host.take(MAX_HOST_LENGTH))
        }
        return RestoredGarage(
            profiles = profiles,
            selectedId = selected.id,
            selectedHost = profiles.first { it.id == selected.id }.host,
        )
    }

    fun updateHost(profiles: List<VehicleProfile>, id: String, rawHost: String): List<VehicleProfile> =
        profiles.map { if (it.id == id) it.copy(host = rawHost.take(MAX_HOST_LENGTH)) else it }

    fun hostFor(profiles: List<VehicleProfile>, id: String): String? =
        profiles.firstOrNull { it.id == id }?.host

    private fun VehiclePreset.toProfile(host: String) = VehicleProfile(
        id = id,
        name = name,
        role = role,
        networkHint = networkHint,
        host = host,
    )

    const val MAX_HOST_LENGTH = 120
}
