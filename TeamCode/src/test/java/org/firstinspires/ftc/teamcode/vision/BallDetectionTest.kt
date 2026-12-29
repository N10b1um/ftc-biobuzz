package org.firstinspires.ftc.teamcode.vision

import org.junit.Assert.*
import org.junit.Test

class BallDetectionTest {
    private val header = 0x424201.toDouble()
    private fun pack(type: Int, x: Int, y: Int, radius: Int): Double =
        ((type.toLong() shl 30) or (x.toLong() shl 20) or (y.toLong() shl 10) or radius.toLong()).toDouble()
    private fun packet(vararg balls: Double): DoubleArray = DoubleArray(8).apply {
        this[0] = header; this[1] = (320 * 1024 + 240).toDouble()
        balls.copyInto(this, 2)
    }

    @Test fun ownAllianceAndPollenOnly() {
        val frame = BallPacket.decode(packet(pack(1, 45, 40, 17), pack(2, 245, 40, 17), pack(3, 175, 40, 15)), 1.0, 0)!!
        assertEquals(listOf(BallType.RED_NECTAR, BallType.POLLEN), frame.collectible(Alliance.RED).map { it.type })
        assertEquals(listOf(BallType.BLUE_NECTAR, BallType.POLLEN), frame.collectible(Alliance.BLUE).map { it.type })
        assertEquals(245.0, frame.balls[1].centerX, 0.0)
        assertEquals(17.0, frame.balls[1].radiusPx, 0.0)
    }

    @Test fun acceptsEmptyAndSdkPaddingButRejectsMalformedPackets() {
        assertTrue(BallPacket.decode(packet().copyOf(32), 1.0, 0)!!.balls.isEmpty())
        assertNull(BallPacket.decode(doubleArrayOf(header), 1.0, 0))
        assertNull(BallPacket.decode(packet(pack(1, 400, 40, 17)), 1.0, 0))
        assertNull(BallPacket.decode(packet(pack(0, 10, 10, 2)), 1.0, 0))
        assertNull(BallPacket.decode(packet(Double.NaN), 1.0, 0))
        assertNull(BallPacket.decode(packet(0.0, pack(1, 40, 40, 17)), 1.0, 0))
        assertNull(BallPacket.decode(packet().apply { this[0] = 0.0 }, 1.0, 0))
    }

    @Test fun repeatedCameraTimestampDoesNotRenewStaleFrame() {
        val tracker = BallFrameTracker()
        val values = packet(pack(1, 45, 40, 17))
        assertNotNull(tracker.update(values, 1.0, 10_000_000L, 0, 250))
        assertNotNull(tracker.update(values, 1.0, 260_000_000L, 0, 250))
        assertNull(tracker.update(values, 1.0, 260_000_001L, 0, 250))
        assertNotNull(tracker.update(packet(), 2.0, 300_000_000L, 0, 250))
        assertNull(tracker.update(values, 3.0, 310_000_000L, 251, 250))
        assertNull(tracker.update(values, 3.0, 310_000_000L, -1, 250))
    }
}
