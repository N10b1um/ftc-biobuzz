package org.firstinspires.ftc.teamcode.module

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver
import com.qualcomm.robotcore.hardware.HardwareMap
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit
import org.firstinspires.ftc.teamcode.config.DriveConfig
import org.firstinspires.ftc.teamcode.config.HardwareNames

/** Heading source used exclusively by Movement for field-relative driving. */
internal class PinpointHeading(private val source: Source) {
    constructor(hardwareMap: HardwareMap) : this(PinpointSource(hardwareMap))

    interface Source {
        fun setup()
        fun readRadians(): Double
    }

    private var rawRadians = 0.0
    private var headingOffset = 0.0
    var radians = 0.0
        private set

    fun setup() {
        source.setup()
        rawRadians = 0.0
        reset()
    }

    fun update() {
        rawRadians = source.readRadians()
        radians = if (rawRadians.isFinite()) AngleUnit.normalizeRadians(rawRadians - headingOffset) else Double.NaN
    }

    /** Use this loop's sample as driver zero without recalibrating the moving IMU. */
    fun reset() {
        if (!rawRadians.isFinite()) return
        headingOffset = rawRadians
        radians = 0.0
    }
}

private class PinpointSource(hardwareMap: HardwareMap) : PinpointHeading.Source {
    private val sensor = hardwareMap.requiredDevice<GoBildaPinpointDriver>(HardwareNames.PINPOINT)

    override fun setup() {
        require(DriveConfig.PINPOINT_X_OFFSET_MM.isFinite())
        require(DriveConfig.PINPOINT_Y_OFFSET_MM.isFinite())
        require(DriveConfig.PINPOINT_TICKS_PER_MM.isFinite() && DriveConfig.PINPOINT_TICKS_PER_MM > 0.0)
        sensor.setOffsets(DriveConfig.PINPOINT_X_OFFSET_MM, DriveConfig.PINPOINT_Y_OFFSET_MM, DistanceUnit.MM)
        sensor.setEncoderResolution(DriveConfig.PINPOINT_TICKS_PER_MM, DistanceUnit.MM)
        sensor.setEncoderDirections(
            direction(DriveConfig.PINPOINT_X_REVERSED), direction(DriveConfig.PINPOINT_Y_REVERSED)
        )
        sensor.resetPosAndIMU()
    }

    override fun readRadians(): Double {
        sensor.update()
        return sensor.position.getHeading(AngleUnit.RADIANS)
    }

    private fun direction(reversed: Boolean) = if (reversed) {
        GoBildaPinpointDriver.EncoderDirection.REVERSED
    } else {
        GoBildaPinpointDriver.EncoderDirection.FORWARD
    }
}
