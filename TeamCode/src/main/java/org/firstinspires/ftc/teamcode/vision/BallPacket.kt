package org.firstinspires.ftc.teamcode.vision

/** SnapScript protocol v1: header, packed frame size and six packed detections. */
internal object BallPacket {
    private const val MAGIC = 0x424201L
    private const val BASE = 1024L
    private const val LIMIT = 1L shl 32

    fun decode(values: DoubleArray, timestamp: Double, receivedNanos: Long): BallFrame? {
        if (values.size < 8 || values[0] != MAGIC.toDouble()) return null
        if (!timestamp.isFinite() || timestamp <= 0.0) return null
        val size = integer(values[1], BASE * BASE) ?: return null
        val width = (size / BASE).toInt()
        val height = (size % BASE).toInt()
        if (width <= 0 || height <= 0) return null
        val balls = mutableListOf<BallDetection>()
        var ended = false
        for (i in 2 until 8) {
            val packed = integer(values[i], LIMIT) ?: return null
            if (packed == 0L) { ended = true; continue }
            if (ended) return null
            val type = when (packed shr 30) {
                1L -> BallType.RED_NECTAR
                2L -> BallType.BLUE_NECTAR
                3L -> BallType.POLLEN
                else -> return null
            }
            val x = ((packed shr 20) and 1023).toInt()
            val y = ((packed shr 10) and 1023).toInt()
            val radius = (packed and 1023).toInt()
            if (x >= width || y >= height || radius !in 1..minOf(width, height)) return null
            balls.add(BallDetection(type, x.toDouble(), y.toDouble(), radius.toDouble()))
        }
        return BallFrame(timestamp, receivedNanos, width, height, balls.toList())
    }

    private fun integer(value: Double, exclusiveMax: Long): Long? =
        if (value.isFinite() && value >= 0.0 && value < exclusiveMax.toDouble() && value == value.toLong().toDouble())
            value.toLong() else null
}

/** A successful poll can repeat an old image; do not renew its age until the camera timestamp changes. */
internal class BallFrameTracker {
    private var timestamp: Double? = null
    private var frame: BallFrame? = null

    fun update(values: DoubleArray, cameraTimestamp: Double, nowNanos: Long, sdkAgeMs: Long,
               maxAgeMs: Long): BallFrame? {
        if (sdkAgeMs < 0 || sdkAgeMs > maxAgeMs || !cameraTimestamp.isFinite() || cameraTimestamp <= 0.0) return null
        if (timestamp != cameraTimestamp) {
            timestamp = cameraTimestamp
            frame = BallPacket.decode(values, cameraTimestamp, nowNanos)
        }
        return frame?.takeIf { it.isFresh(nowNanos, maxAgeMs) }
    }

    fun clear() { timestamp = null; frame = null }
}
