package com.carpilot.android.core

import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

class VehicleGarageTest {
    @Test
    fun garageHasFourOrderedShowcaseCarsWithConservativeDefaults() {
        val defaults = VehicleGarage.defaults()

        assertEquals(4, defaults.size)
        assertEquals(listOf("car_1", "car_2", "car_3", "car_4"), defaults.map { it.id })
        assertEquals(listOf("1 号车", "2 号车", "3 号车", "4 号车"), defaults.map { it.name })
        assertEquals("192.168.150.3", defaults[0].host)
        assertEquals("192.168.150.2", defaults[1].host)
        assertEquals("", defaults[2].host)
        assertEquals("", defaults[3].host)
        assertTrue(defaults[0].role.contains("物流运输"))
        assertTrue(defaults[2].role.contains("信号灯停车"))
        assertTrue(defaults[3].role.contains("违章抓拍"))
        assertTrue(defaults[2].networkHint.contains("现场"))
        assertEquals("deepseek-flash", AiProvider.DEEPSEEK.defaultModel)
    }

    @Test
    fun firstUpgradeMigratesLegacyHostOnlyToTheSelectedCar() {
        val upgradedDefault = VehicleGarage.restore(
            savedHosts = emptyMap(),
            legacyHost = "10.0.2.2",
            savedSelectedId = null,
        )
        assertEquals("car_1", upgradedDefault.selectedId)
        assertEquals("10.0.2.2", upgradedDefault.selectedHost)
        assertEquals("192.168.150.2", upgradedDefault.profiles[1].host)
        assertEquals("", upgradedDefault.profiles[2].host)

        val selectedSecond = VehicleGarage.restore(
            savedHosts = emptyMap(),
            legacyHost = "10.0.2.2",
            savedSelectedId = "car_2",
        )
        assertEquals("car_2", selectedSecond.selectedId)
        assertEquals("192.168.150.3", selectedSecond.profiles[0].host)
        assertEquals("10.0.2.2", selectedSecond.profiles[1].host)
        assertEquals("10.0.2.2", selectedSecond.selectedHost)
    }

    @Test
    fun savedHostsOverrideLegacyIncludingExplicitBlankOldCarAddress() {
        val restored = VehicleGarage.restore(
            savedHosts = mapOf("car_1" to "", "car_2" to "10.0.0.8", "car_3" to null, "car_4" to ""),
            legacyHost = "10.0.2.2",
            savedSelectedId = "car_4",
        )

        assertEquals("car_4", restored.selectedId)
        assertEquals("", restored.selectedHost)
        assertEquals("", restored.profiles[0].host)
        assertEquals("10.0.0.8", restored.profiles[1].host)
        assertEquals("", restored.profiles[2].host)
    }

    @Test
    fun unknownSelectionFallsBackAndHostEditingStaysBoundToTheChosenCar() {
        val restored = VehicleGarage.restore(
            savedHosts = emptyMap(),
            legacyHost = null,
            savedSelectedId = "car_99",
        )
        assertEquals("car_1", restored.selectedId)
        assertEquals("192.168.150.3", restored.selectedHost)

        val edited = VehicleGarage.updateHost(restored.profiles, "car_3", " 172.20.10.6 ")
        assertEquals(" 172.20.10.6 ", VehicleGarage.hostFor(edited, "car_3"))
        assertEquals("192.168.150.3", VehicleGarage.hostFor(edited, "car_1"))
        assertEquals("192.168.150.2", VehicleGarage.hostFor(edited, "car_2"))
        assertNull(VehicleGarage.hostFor(edited, "car_99"))

        val capped = VehicleGarage.updateHost(edited, "car_3", "h".repeat(200))
        assertEquals(VehicleGarage.MAX_HOST_LENGTH, VehicleGarage.hostFor(capped, "car_3")!!.length)
    }
}
