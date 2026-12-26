package org.firstinspires.ftc.teamcode.config.subSystem

import com.seattlesolvers.solverslib.hardware.motors.Motor
import com.seattlesolvers.solverslib.util.MathUtils
import org.firstinspires.ftc.teamcode.config.Robot
import kotlin.math.abs
import kotlin.math.roundToInt

class TurretSS(
    private val robot: Robot
) {
    init {
        robot.turretM.inverted = true
        robot.turretM.resetEncoder()
        robot.turretM.setRunMode(Motor.RunMode.PositionControl)
        robot.turretM.setBuffer(0.9)
        robot.turretM.positionCoefficient = 0.0006
        this.setDegTolerance(0.5)
    }
    private val ticksPerDeg: Double = 8192.0 / 360.0 * 2.75
    private val minDeg: Int = -180
    private val maxDeg: Int = 180
    val currentDeg: Double
        get() = robot.turretM.currentPosition / (8192.0 * 2.75) / 360
    var targetDeg: Int = 0
        set(value) { field = value.coerceIn(minDeg, maxDeg) }
    val targetTicks: Int
        get() = degToTick(targetDeg)
    private var rawDeg: Double = 0.0

    /**
     * Runs the turret to a target Degree
     */
    fun calcTurret(deg: Int) {
        this.rawDeg = deg - Math.toDegrees(robot.follower.pose().heading())
        this.targetDeg = closestInRange(MathUtils.normalizeDegrees(this.rawDeg, false)).roundToInt()
        robot.turretM.setBuffer(
            if (robot.follower.pose().y() in 66.0..76.0) {
                0.25
            }
            else {
                0.9
            }
        )
        robot.turretM.setTargetPosition(degToTick(targetDeg))
        if (!robot.turretM.atTargetPosition()) {
            robot.turretM.set(-1.0)
        } else {
            robot.turretM.set(0.0)
        }
    }

    private fun closestInRange(angle: Double): Double {
        val current = currentDeg
        return listOf(angle - 360.0, angle, angle + 360.0)
            .filter { it >= minDeg && it <= maxDeg }
            .minByOrNull { abs(it - current) } ?: angle
    }

    private fun setDegTolerance(deg: Double) {
        robot.turretM.setPositionTolerance(deg * (8192 / 360 * 2.75))
    }

    fun degToTick(deg: Int): Int {
        return deg * (8192 / 360 * 2.75).roundToInt()
    }

    fun atTarget(): Boolean = robot.turretM.atTargetPosition()

    fun reset() {
        robot.turretM.resetEncoder()
        robot.turretM.stopAndResetEncoder()
    }
}