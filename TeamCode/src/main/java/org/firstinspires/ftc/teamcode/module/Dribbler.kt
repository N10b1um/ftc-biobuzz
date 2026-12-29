package org.firstinspires.ftc.teamcode.module

import com.qualcomm.robotcore.hardware.DcMotor
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.hardware.DcMotorSimple
import com.qualcomm.robotcore.hardware.HardwareMap
import org.firstinspires.ftc.robotcore.external.Telemetry
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit
import org.firstinspires.ftc.teamcode.config.IntakeConfig
import org.firstinspires.ftc.teamcode.config.HardwareNames
import org.firstinspires.ftc.teamcode.config.ModuleConfig

/** Intake module with sensor caching and nonblocking jam recovery. */
class Dribbler internal constructor(
    private val motor: DcMotorEx?,
    private val seconds: () -> Double = { System.nanoTime() / 1_000_000_000.0 }
) {
    constructor(hardwareMap: HardwareMap) : this(
        if (ModuleConfig.ENABLE_INTAKE) hardwareMap.requiredDevice<DcMotorEx>(HardwareNames.INTAKE) else null
    )

    enum class DribblerState { IDLE, INTAKE, DROP, CLEARING_JAM }

    private val antiJam = AntiJamController()
    val state: DribblerState get() = antiJam.state
    var currentAmps = 0.0
        private set
    var velocity = 0.0
        private set
    private var requestedPower = 0.0
    private var lastPoll = Double.NEGATIVE_INFINITY

    fun setup() {
        motor?.apply {
            power = 0.0
            zeroPowerBehavior = DcMotor.ZeroPowerBehavior.BRAKE
            mode = DcMotor.RunMode.RUN_WITHOUT_ENCODER
            direction = if (IntakeConfig.INVERT_MOTOR) DcMotorSimple.Direction.REVERSE else DcMotorSimple.Direction.FORWARD
        }
        stop()
    }

    /** Repeated intake requests preserve recovery timing; drop and idle interrupt recovery. */
    fun setDribblerState(requested: DribblerState, power: Double = 1.0) {
        requestedPower = if (power.isFinite()) power.coerceIn(0.0, 1.0) else 0.0
        if (motor == null || requested == DribblerState.IDLE ||
            (requested == DribblerState.INTAKE && requestedPower == 0.0)) {
            stop()
            return
        }
        antiJam.request(requested, seconds())
        if (requested == DribblerState.DROP) motor.power = ejectPower()
    }

    fun update() {
        if (motor == null) {
            stop()
            return
        }
        val now = seconds()
        val sampled = now - lastPoll >= IntakeConfig.CURRENT_POLL_INTERVAL_MS.coerceAtLeast(0) / 1000.0
        if (sampled) {
            currentAmps = motor.getCurrent(CurrentUnit.AMPS)
            velocity = motor.velocity
            lastPoll = now
        }
        val intakePower = intakePower()
        antiJam.update(now, sampled, intakePower, velocity, currentAmps)
        motor.power = when (state) {
            DribblerState.IDLE -> 0.0
            DribblerState.INTAKE -> intakePower
            DribblerState.DROP, DribblerState.CLEARING_JAM -> ejectPower()
        }
    }

    /** Stops hardware immediately, including during automatic jam recovery. */
    fun stop() {
        antiJam.stop()
        requestedPower = 0.0
        motor?.power = 0.0
    }

    fun log(telemetry: Telemetry) {
        telemetry.addData("Intake enabled", motor != null)
        telemetry.addData("Intake state", state)
        telemetry.addData("Intake current (A)", currentAmps)
        telemetry.addData("Intake velocity (ticks/s)", velocity)
    }

    private fun intakePower(): Double = IntakeConfig.INTAKE_POWER.let {
        if (it.isFinite()) requestedPower * it.coerceIn(0.0, 1.0) else 0.0
    }

    private fun ejectPower(): Double = IntakeConfig.EJECT_POWER.let {
        if (it.isFinite()) it.coerceIn(-1.0, 0.0) else 0.0
    }
}
