package org.firstinspires.ftc.teamcode.config.subSystem

import com.pedropathing.ivy.Command
import com.seattlesolvers.solverslib.hardware.motors.Motor
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit
import org.firstinspires.ftc.teamcode.config.Robot
import org.firstinspires.ftc.teamcode.config.util.StateUtil
import kotlin.math.abs

class IntakeSS(
    private val robot: Robot
) {
    init {
        // Intake Motor
        robot.intakeM.setRunMode(Motor.RunMode.VelocityControl)
        robot.intakeM.setZeroPowerBehavior(Motor.ZeroPowerBehavior.FLOAT)
        robot.intakeM.setBuffer(0.9)
        robot.intakeM.inverted = false
        robot.intakeM.setVeloCoefficients(1.0, 0.0, 0.000)
        robot.intakeM.setFeedforwardCoefficients(100.0, 1.4)

        // transfer Motor
        robot.transferM.setRunMode(Motor.RunMode.VelocityControl)
        robot.transferM.setZeroPowerBehavior(Motor.ZeroPowerBehavior.FLOAT)
        robot.transferM.setBuffer(0.9)
        robot.transferM.inverted = true
        robot.transferM.setVeloCoefficients(1.0, 0.0, 0.000)
        robot.transferM.setFeedforwardCoefficients(100.0, 1.83)
    }

    /**
     * The Velocity of the intake like what did you think it would be???
     */
    var intakeSpeed: Double = robot.intakeDef
    /**
     * The Velocity of the transfer like what did you think it would be???
     */
    var transferSpeed: Double = robot.intakeDef
    private var currentVel: Double = 0.0
    private var pidfVelocity: Double = 0.0
    private var velocityThreshold: Double = 480.0
    private var milliAmpsThreshold: Double = 2000.0
    private var lastMilliAmps: Double = 0.0
    private var rev = true

    fun runIntake(): Command = Command.build()
        .setExecute {
            lastMilliAmps = robot.transferM.motorEx.getCurrent(CurrentUnit.MILLIAMPS)
            if (StateUtil.isTransferFullOver) {
                StateUtil.isTransferFull = false
                this.intakeSpeed = robot.intakeDef
                this.transferSpeed = robot.intakeDef
            }
            if ((abs(robot.transferM.velocity) <= this.velocityThreshold) &&
                abs(robot.transferM.motorEx.getCurrent(CurrentUnit.MILLIAMPS) - lastMilliAmps) <= milliAmpsThreshold) {
                StateUtil.isTransferFull = true
            } else {
                StateUtil.isTransferFull = false
                StateUtil.isTransferFullOver = false
            }
            robot.intakeM.set(this.intakeSpeed)
            robot.transferM.set(this.transferSpeed)
        }
        .setEnd { robot.intakeM.stopMotor(); robot.transferM.stopMotor() }
        .requiring(robot.intakeM, robot.transferM)

    private fun setRev(state: Boolean) {
        if (this.rev != state) {
            this.rev = state
        }
        robot.intakeM.inverted = !this.rev
    }

    fun reverseIntake(state: Boolean) {setRev(state)}

    fun isFullDeadline(): Command {
        return Command.build()
            .setDone { StateUtil.isTransferFull }
    }
}