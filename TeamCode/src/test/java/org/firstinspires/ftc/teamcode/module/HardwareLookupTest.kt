package org.firstinspires.ftc.teamcode.module

import com.qualcomm.robotcore.hardware.HardwareMap
import org.firstinspires.ftc.teamcode.config.HardwareNames
import org.firstinspires.ftc.teamcode.config.ModuleConfig
import org.firstinspires.ftc.teamcode.support.ConfigSnapshot
import org.junit.After
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Test

class HardwareLookupTest {
    private val snapshot = ConfigSnapshot()
    // SDK lookup initializes Android storage, unavailable in local JVM tests.
    private val emptyMap = object : HardwareMap(null, null) {
        override fun <T> tryGet(classOrInterface: Class<out T>, deviceName: String): T? = null
    }

    @After fun restoreConfig() = snapshot.close()

    @Test fun missingIntakeIsReportedByName() {
        ModuleConfig.ENABLE_INTAKE = true
        val error = assertThrows(IllegalArgumentException::class.java) { Dribbler(emptyMap) }
        assertTrue(error.message.orEmpty().contains(HardwareNames.INTAKE))
    }

    @Test fun missingDriveMotorIsReportedByName() {
        ModuleConfig.ENABLE_DRIVETRAIN = true
        ModuleConfig.ENABLE_PINPOINT = false
        val error = assertThrows(IllegalArgumentException::class.java) { Movement(emptyMap) }
        assertTrue(error.message.orEmpty().contains(HardwareNames.FRONT_LEFT))
    }

    @Test fun enabledPinpointCannotSilentlyDisappear() {
        ModuleConfig.ENABLE_DRIVETRAIN = true
        ModuleConfig.ENABLE_PINPOINT = true
        val error = assertThrows(IllegalArgumentException::class.java) { Movement(emptyMap) }
        assertTrue(error.message.orEmpty().contains(HardwareNames.PINPOINT))
    }
}
