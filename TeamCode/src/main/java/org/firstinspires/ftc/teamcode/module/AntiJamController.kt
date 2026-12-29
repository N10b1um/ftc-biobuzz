package org.firstinspires.ftc.teamcode.module

import org.firstinspires.ftc.teamcode.config.IntakeConfig
import org.firstinspires.ftc.teamcode.module.Dribbler.DribblerState
import kotlin.math.abs

/** Time is supplied by the caller so recovery can be tested without hardware or sleeps. */
internal class AntiJamController {
    var state = DribblerState.IDLE
        private set
    private var stateSince = 0.0
    private var stallSince: Double? = null

    fun request(next: DribblerState, now: Double) {
        require(next != DribblerState.CLEARING_JAM) { "Jam recovery is automatic" }
        if (next == DribblerState.INTAKE && state == DribblerState.CLEARING_JAM) return
        transition(next, now)
    }

    fun stop() {
        state = DribblerState.IDLE
        stallSince = null
    }

    fun update(now: Double, sampled: Boolean, intakePower: Double, velocity: Double, currentAmps: Double) {
        when (state) {
            DribblerState.INTAKE -> monitorStall(now, sampled, intakePower, velocity, currentAmps)
            DribblerState.CLEARING_JAM -> if (!IntakeConfig.ENABLE_ANTI_JAM ||
                now - stateSince >= safeDuration(IntakeConfig.ANTI_JAM_REVERSE_TIME_SEC)) {
                transition(DribblerState.INTAKE, now)
            }
            else -> Unit
        }
    }

    private fun monitorStall(now: Double, sampled: Boolean, intakePower: Double, velocity: Double, currentAmps: Double) {
        if (!IntakeConfig.ENABLE_ANTI_JAM || now - stateSince < safeDuration(IntakeConfig.STARTUP_GRACE_SEC) ||
            intakePower <= 0.0 || intakePower < IntakeConfig.MIN_JAM_DETECTION_POWER) {
            stallSince = null
            return
        }
        if (!sampled) return
        val stalled = (velocity.isFinite() && abs(velocity) < IntakeConfig.STALL_VELOCITY_THRESHOLD_TICKS) ||
            (currentAmps.isFinite() && currentAmps >= IntakeConfig.JAM_CURRENT_THRESHOLD_AMPS)
        if (!stalled) {
            stallSince = null
            return
        }
        val since = stallSince
        if (since == null) {
            stallSince = now
        } else if (now - since >= safeDuration(IntakeConfig.JAM_DETECTION_DELAY_SEC)) {
            transition(DribblerState.CLEARING_JAM, now)
        }
    }

    private fun transition(next: DribblerState, now: Double) {
        if (state == next) return
        state = next
        stateSince = now
        stallSince = null
    }

    private fun safeDuration(value: Double): Double = if (value.isFinite()) value.coerceAtLeast(0.0) else 0.0
}
