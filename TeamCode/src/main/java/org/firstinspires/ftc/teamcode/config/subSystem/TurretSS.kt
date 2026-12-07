package org.firstinspires.ftc.teamcode.config.subSystem

import com.seattlesolvers.solverslib.hardware.motors.Motor
import org.firstinspires.ftc.teamcode.config.Robot

class TurretSS(
    private val robot: Robot
) {
    init {
        robot.turretM.resetEncoder()
        robot.turretM.setRunMode(Motor.RunMode.PositionControl)
        robot.turretM.positionCoefficient = 0.05
        this.setDegTolerance(3.0)
    }
    private val minDeg: Int = -180
    private val maxDeg: Int = 180
    val currentDeg: Int
        get() = robot.turretM.currentPosition / (8192 / 360 * 2.75).toInt()
    var targetDeg: Int = 0
        set(value) { field = value.coerceIn(minDeg, maxDeg) }

    /**
     * Runs the turret to a target Degree
     */
    fun calcTurret(deg: Int) {
        this.targetDeg = (deg - robot.follower.pose().heading().toInt())
        robot.fireM.setTargetPosition(degToTick(targetDeg))
        while (!robot.turretM.atTargetPosition()) {
            robot.turretM.set(0.1)
        }
        robot.turretM.set(0.0)
    }

    fun degToTick(deg: Int): Int {
        return deg * (8192 / 360 * 2.75).toInt()
    }

    fun reset() {
        robot.turretM.resetEncoder()
        robot.turretM.stopAndResetEncoder()
    }

    private fun setDegTolerance(deg: Double) {
        robot.turretM.setPositionTolerance(deg * (8192 / 360 * 2.75))
    }
}