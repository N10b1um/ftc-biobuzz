package org.firstinspires.ftc.teamcode.module

import com.qualcomm.robotcore.hardware.HardwareMap

/** Only disabled modules may omit devices from the robot configuration. */
internal inline fun <reified T : Any> HardwareMap.requiredDevice(name: String): T =
    requireNotNull(tryGet(T::class.java, name)) {
        "Expected ${T::class.java.simpleName} named '$name' in the active robot configuration"
    }
