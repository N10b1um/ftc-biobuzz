package org.firstinspires.ftc.teamcode.module

import org.firstinspires.ftc.teamcode.types.MovementParams
import org.junit.Assert.assertEquals
import org.junit.Test

class PinpointHeadingTest {
    private var angle = 0.0
    private var calibrations = 0
    private var reads = 0
    private val heading = PinpointHeading(object : PinpointHeading.Source {
        override fun setup() { calibrations++ }
        override fun readRadians(): Double {
            reads++
            return angle
        }
    }).apply { setup() }

    private fun sample(degrees: Double) {
        angle = Math.toRadians(degrees)
        heading.update()
    }

    @Test fun resetUsesCurrentSampleAndTracksFurtherTurnsWithoutRecalibration() {
        sample(30.0)
        sample(45.0)
        heading.reset()
        assertEquals(0.0, heading.radians, 0.0)
        assertEquals(2, reads)
        sample(135.0)
        val command = MovementParams(1.0, 0.0, 0.0).robotRelative(heading.radians)
        assertEquals(0.0, command.forward, 1e-9)
        assertEquals(1.0, command.strafe, 1e-9)
        assertEquals(1, calibrations)
    }

    @Test fun repeatedResetsUseAbsoluteSamplesAcrossAngleWrap() {
        sample(60.0)
        heading.reset()
        sample(179.0)
        heading.reset()
        sample(-179.0)
        assertEquals(2.0, Math.toDegrees(heading.radians), 1e-9)
        assertEquals(1, calibrations)
    }

    @Test fun invalidSampleCannotPoisonTheOffset() {
        sample(10.0)
        heading.reset()
        sample(Double.NaN)
        heading.reset()
        sample(15.0)
        assertEquals(5.0, Math.toDegrees(heading.radians), 1e-9)
    }
}
