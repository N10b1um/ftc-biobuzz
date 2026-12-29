package org.firstinspires.ftc.teamcode.module

import com.qualcomm.hardware.limelightvision.LLResult
import com.qualcomm.hardware.limelightvision.Limelight3A
import com.qualcomm.robotcore.hardware.HardwareMap
import org.firstinspires.ftc.robotcore.external.Telemetry
import org.firstinspires.ftc.teamcode.config.CameraConfig
import org.firstinspires.ftc.teamcode.config.HardwareNames
import org.firstinspires.ftc.teamcode.vision.BallFrame
import org.firstinspires.ftc.teamcode.vision.BallFrameTracker

/** Owns one Limelight. The camera runs one configured pipeline at a time. */
class Camera(private val hardwareMap: HardwareMap) : AutoCloseable {
    private var limelight: Limelight3A? = null
    private var selectedPipeline: Int? = null
    private val tracker = BallFrameTracker()

    fun setup() {
        if (limelight != null) return
        val device = hardwareMap.requiredDevice<Limelight3A>(HardwareNames.CAMERA)
        limelight = device
        try {
            device.setPollRateHz(CameraConfig.POLL_RATE_HZ)
            check(selectPipeline(CameraConfig.BALL_PIPELINE)) { "Limelight pipeline switch failed" }
            device.start()
        } catch (e: Exception) {
            close()
            throw e
        }
    }

    /** Switch explicitly on a mode transition, not every loop. Wait for the matching result. */
    fun selectPipeline(index: Int): Boolean {
        require(index in 0..9)
        val device = limelight ?: return false
        if (selectedPipeline == index) return true
        tracker.clear()
        selectedPipeline = null
        if (!device.pipelineSwitch(index)) return false
        selectedPipeline = index
        return true
    }

    /** Current SDK result, including fiducials when a tag pipeline is selected. */
    fun latestResult(): LLResult? {
        val device = limelight ?: return null
        if (!device.isConnected) return null
        val result = device.latestResult ?: return null
        if (result.pipelineIndex != selectedPipeline || result.staleness !in 0..CameraConfig.MAX_FRAME_AGE_MS) return null
        return result
    }

    fun latestFrame(): BallFrame? {
        if (selectedPipeline != CameraConfig.BALL_PIPELINE) return null
        val result = latestResult() ?: return null
        return tracker.update(result.pythonOutput, result.timestamp, System.nanoTime(), result.staleness, CameraConfig.MAX_FRAME_AGE_MS)
    }

    fun log(telemetry: Telemetry) {
        telemetry.addData("Limelight", if (limelight?.isConnected == true) "Connected" else "Disconnected")
        telemetry.addData("Pipeline", selectedPipeline ?: "None")
        val frame = latestFrame()
        if (frame == null) {
            telemetry.addData("Balls", "No fresh ball result")
            return
        }
        telemetry.addData("Balls", frame.balls.size)
        frame.balls.forEachIndexed { index, ball ->
            telemetry.addData("Ball ${index + 1}", "%s x=%.0f y=%.0f r=%.0f", ball.type, ball.centerX, ball.centerY, ball.radiusPx)
        }
    }

    override fun close() {
        val active = limelight
        limelight = null
        selectedPipeline = null
        tracker.clear()
        active?.stop()
    }
}
