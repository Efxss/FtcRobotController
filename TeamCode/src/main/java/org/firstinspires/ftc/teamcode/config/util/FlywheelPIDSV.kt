package org.firstinspires.ftc.teamcode.config.util

import com.seattlesolvers.solverslib.controller.PIDController
import com.seattlesolvers.solverslib.controller.wpilibcontroller.SimpleMotorFeedforward
import kotlin.math.abs

data class PIDSV(val kP: Double, val kI: Double, val kD: Double, val kS: Double, val kV: Double)

class FlywheelPIDSV {
    companion object {
        const val REF_VOLTS = 12.0
        private const val I_ZONE = 200.0
        private const val I_MAX_POWER = 0.15
    }

    private val pid = PIDController(0.0, 0.0, 0.0)

    fun calculate(target: Double, velocity: Double, volts: Double, gains: PIDSV): Double {
        if (target <= 0.0) {
            reset()
            return 0.0
        }
        pid.setPID(gains.kP, gains.kI, gains.kD)
        val maxIntegral = if (gains.kI > 0.0) I_MAX_POWER / gains.kI else 0.0
        pid.integrationControl.setIntegrationBounds(-maxIntegral, maxIntegral)
        if (abs(target - velocity) > I_ZONE) pid.clearTotalError()
        val power = pid.calculate(velocity, target) + SimpleMotorFeedforward(gains.kS, gains.kV).calculate(target)
        return (power * REF_VOLTS / volts.coerceAtLeast(9.0)).coerceIn(0.0, 1.0)
    }

    fun reset() = pid.reset()
}
