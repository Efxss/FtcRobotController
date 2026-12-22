package org.firstinspires.ftc.teamcode.config.util

import com.bylazar.configurables.annotations.Configurable

/**
 * The flywheel gains the robot uses.
 * The tuner fills these in when it finishes but that only lasts in ram so enter the values here
 */
@Configurable
object FlywheelGains {
    @JvmField var kP: Double = 0.0061662
    @JvmField var kI: Double = 0.0122346
    @JvmField var kD: Double = 0.0
    @JvmField var kS: Double = 0.1527537
    @JvmField var kV: Double = 0.0004316

    fun get(): PIDSV = PIDSV(kP, kI, kD, kS, kV)

    fun set(gains: PIDSV) {
        kP = gains.kP
        kI = gains.kI
        kD = gains.kD
        kS = gains.kS
        kV = gains.kV
    }
}
