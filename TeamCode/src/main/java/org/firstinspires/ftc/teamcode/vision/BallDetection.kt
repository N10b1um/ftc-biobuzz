package org.firstinspires.ftc.teamcode.vision

/** Physical game elements, not the alliance selection. BIOBUZZ manual §9.8. */
enum class BallType(val diameterMm: Int) {
    RED_NECTAR(91), BLUE_NECTAR(91), POLLEN(71)
}

enum class Alliance { RED, BLUE }

fun BallType.isCollectible(alliance: Alliance): Boolean = when (this) {
    BallType.POLLEN -> true
    BallType.RED_NECTAR -> alliance == Alliance.RED
    BallType.BLUE_NECTAR -> alliance == Alliance.BLUE
}

/** Pixel coordinates in the actual frame, with (0,0) at its top-left. */
data class BallDetection(
    val type: BallType,
    val centerX: Double,
    val centerY: Double,
    val radiusPx: Double
)

/** Immutable snapshot from a single frame, decoded from one Limelight result. */
data class BallFrame(
    val cameraTimestamp: Double,
    val receivedNanos: Long,
    val width: Int,
    val height: Int,
    val balls: List<BallDetection>
) {
    fun collectible(alliance: Alliance): List<BallDetection> = balls.filter { it.type.isCollectible(alliance) }

    fun isFresh(nowNanos: Long, maxAgeMs: Long): Boolean {
        if (maxAgeMs < 0) return false
        val age = nowNanos - receivedNanos
        return age >= 0 && age / 1_000_000.0 <= maxAgeMs
    }
}
