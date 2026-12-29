package org.firstinspires.ftc.teamcode.opmodes.teleop

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import org.firstinspires.ftc.teamcode.module.Camera
import org.firstinspires.ftc.teamcode.vision.Alliance

/** Camera-only diagnostics: no drivetrain, intake, shooter or storage hardware is initialized. */
@TeleOp(name = "Ball Vision Diagnostics", group = "Tuning")
class BallVisionOpMode : LinearOpMode() {
    override fun runOpMode() {
        val camera = Camera(hardwareMap)
        var alliance = Alliance.RED
        try {
            camera.setup()
            telemetry.setMsTransmissionInterval(100)
            while (opModeInInit() || opModeIsActive()) {
                if (gamepad1.x) alliance = Alliance.BLUE
                if (gamepad1.b) alliance = Alliance.RED
                camera.log(telemetry)
                telemetry.addData("Alliance (B red / X blue)", alliance)
                val frame = camera.latestFrame()
                telemetry.addData("Collectible", frame?.collectible(alliance)?.size ?: "No fresh frame")
                telemetry.update()
                sleep(50)
            }
        } finally {
            camera.close()
        }
    }
}
