package org.firstinspires.ftc.teamcode.config

/** Hardware switches are read at initialization; restart the OpMode after changing them. */
object ModuleConfig {
    @JvmField var ENABLE_DRIVETRAIN = true
    @JvmField var ENABLE_PINPOINT = true
    @JvmField var ENABLE_CAMERA = false // Enable after configuring the webcam.
    @JvmField var ENABLE_INTAKE = true
}
