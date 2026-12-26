package org.firstinspires.ftc.teamcode.config.subSystem

import com.pedropathing.ivy.Command
import com.qualcomm.robotcore.util.ElapsedTime
import com.seattlesolvers.solverslib.hardware.motors.Motor
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit
import org.firstinspires.ftc.teamcode.config.Robot
import org.firstinspires.ftc.teamcode.config.util.StateUtil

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
        //robot.transferM.setVeloCoefficients(1.0, 0.0, 0.000)
        //robot.transferM.setFeedforwardCoefficients(100.0, 1.83)

        // Ball Sensor
        robot.ballSensor.enableLed(false)
    }

    /**
     * The Velocity of the intake like what did you think it would be???
     */
    var intakeSpeed: Double = robot.intakeDef
    /**
     * The Velocity of the transfer like what did you think it would be???
     */
    var transferSpeed: Double = 0.4
    private var fullTimer: ElapsedTime = ElapsedTime()
    private var fullTimerBool: Boolean = false
    private var currentVel: Double = 0.0
    private var pidfVelocity: Double = 0.0
    private var transferVelocityThreshold: Double = 560.0
    private var milliAmpsThreshold: Double = 3000.0
    private var rev = true

    fun runIntake(): Command = Command.build()
        .setExecute {
            robot.ballSensor.getDistance(DistanceUnit.MM)
            if (StateUtil.isTransferFullOver) {
                StateUtil.isTransferFull = false
                this.intakeSpeed = robot.intakeDef
                this.transferSpeed = robot.intakeDef
            }
            if (robot.ballSensor.getDistance(DistanceUnit.MM) <= 35.0) {
                if (!fullTimerBool) {
                    fullTimer.reset()
                    fullTimerBool = true
                }
                StateUtil.isTransferFull = fullTimer.milliseconds() >= 500.0
            } else {
                StateUtil.isTransferFull = false
                StateUtil.isTransferFullOver = false
                fullTimerBool = false
            }
            robot.intakeM.set(this.intakeSpeed)
            robot.transferM.set(this.transferSpeed)
        }
        .setEnd { robot.intakeM.stopMotor(); robot.transferM.stopMotor(); fullTimerBool = false }
        .requiring(robot.intakeM, robot.transferM)

    private fun setRev(state: Boolean) {
        if (this.rev == state) {
            return
        }
        if (this.rev != state) {
            this.rev = state
            robot.intakeM.inverted = this.rev
            return
        }
    }

    fun reverseIntake(state: Boolean) {setRev(state)}

    fun isFullDeadline(): Command {
        return Command.build()
            .setDone { StateUtil.isTransferFull }
    }
}