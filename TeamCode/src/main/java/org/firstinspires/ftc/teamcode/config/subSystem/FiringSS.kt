package org.firstinspires.ftc.teamcode.config.subSystem

import com.pedropathing.ivy.Command
import com.pedropathing.ivy.commands.Commands
import com.pedropathing.ivy.groups.Groups
import com.pedropathing.ivy.groups.Groups.sequential
import com.pedropathing.math.Pose
import com.qualcomm.robotcore.hardware.DcMotor
import com.qualcomm.robotcore.util.ElapsedTime
import com.seattlesolvers.solverslib.hardware.motors.Motor
import org.firstinspires.ftc.teamcode.config.Robot
import org.firstinspires.ftc.teamcode.config.util.MathUtil
import org.firstinspires.ftc.teamcode.config.util.StateUtil
import kotlin.math.abs
import kotlin.math.roundToInt

class FiringSS(
    private val robot: Robot,
    private val alliance: Robot.Alliance,
    private val intakeSS: IntakeSS,
) {
    init {
        robot.fireM.inverted = false
        robot.fireM.setRunMode(Motor.RunMode.VelocityControl)
        robot.fireM.setZeroPowerBehavior(Motor.ZeroPowerBehavior.FLOAT)
        robot.fireM.setBuffer(1.0)
        robot.fireM.motor.mode = DcMotor.RunMode.RUN_WITHOUT_ENCODER
    }
    private var fieldHalf: Robot.FieldHalf = Robot.FieldHalf.TOP
    private var currentVel: Double = 0.0
    private val servoBlock: Double = 0.18
    private val servoGo: Double = 0.42
    private var distance: Double = 0.0
    private var blockerOpen: Boolean = false
    private var inTolerance: Boolean = false
    private val steadyTimer = ElapsedTime()
    private val volts: Double
        get() = robot.getVolts()
    private var firstBallGone: Boolean = false
    private lateinit var refPose: Pose
    var initRampVel = 0.28
    var lastRampVel = 0.5
    var kP: Double = 10.0
    var kI: Double = 0.0
    var kD: Double = 0.0
    var kS: Double = 100.0
    var kV: Double = 1.4
    var voltRef: Double = 12.0
    var velAtFire: Double = 0.0
        private set
    var volleyMinVel: Double = 0.0
        private set
    var shotDropThreshold: Double = 70.0
    var power: Double = 0.0
    var hoodAngle: Double = 0.0
    var speedTolerance: Double = 47.0
    var steadyMs: Double = 250.0
    var readyTimeoutMs: Double = 1000.0
    var gateLeadMs: Double = 100.0

    fun letGo(): Command {
        return sequential(
            Commands.instant {
                robot.pollenBS.set(servoGo)
                velAtFire = currentVel
                volleyMinVel = currentVel
                firstBallGone = false
                blockerOpen = true
            },
            Commands.waitMs(500.0), // Was 500
            Commands.instant {
                robot.pollenBS.set(servoBlock)
                blockerOpen = false
            },
            Commands.instant { StateUtil.isFiring = false },
        ).requiring(robot.pollenBS)
    }

    fun execFiring(): Command {
        var fireSpeed = robot.intakeFireNonFull
        return sequential(
            Commands.instant { StateUtil.isFiring = true },
            waitForSpeed(),
            Commands.instant {
                fireSpeed = if (StateUtil.isTransferFull) robot.intakeFireFull else robot.intakeFireNonFull
                intakeSS.transferSpeed = 0.0 // Nothing pushing on the balls while the gate swings open
            },
            Groups.parallel(
                letGo(),
                sequential(
                    Commands.waitMs(gateLeadMs),
                    Commands.instant { intakeSS.transferSpeed = fireSpeed },
                ),
            ),
            Commands.instant { intakeSS.transferSpeed = robot.intakeDef },
        )
    }

    fun calcFiring(autoCalc: Boolean = true): Command {
        return Groups.parallel(
            Commands.infinite {
                this.currentVel = robot.fireM.correctedVelocity
                if (blockerOpen) {
                    volleyMinVel = volleyMinVel.coerceAtMost(this.currentVel)
                    if (velAtFire - this.currentVel > shotDropThreshold) firstBallGone = true
                }
                if (autoCalc) {
                    refPose = when (alliance) {
                        Robot.Alliance.BLUE -> when (this.fieldHalf) {
                            Robot.FieldHalf.TOP -> robot.topBlueRefPose
                            Robot.FieldHalf.BOTTOM -> robot.bottomBlueRefPose
                        }
                        Robot.Alliance.RED -> when (this.fieldHalf) {
                            Robot.FieldHalf.TOP -> robot.topRedRefPose
                            Robot.FieldHalf.BOTTOM -> robot.bottomRedRefPose
                        }
                    }
                    distance = robot.follower.pose().distance(refPose)
                    this.power = robot.fireTab.get(distance).coerceIn(0.0, 1.0)
                    this.hoodAngle = robot.fireHoodTab.get(distance).coerceIn(0.0, 1.0)
                }
                robot.hoodDS.set(this.hoodAngle)
                applyGains()
                val nowInTolerance = abs(targetVel() - this.currentVel) <= speedTolerance
                if (nowInTolerance && !inTolerance) steadyTimer.reset()
                inTolerance = nowInTolerance
                robot.fireM.set(holdPower())
            },
            Commands.infinite {
                robot.turret.calcTurret(Math.toDegrees(MathUtil.cellRadian(robot.follower.pose(), this.fieldHalf, this.alliance, this.robot)).roundToInt())
            }
        )
    }

    fun calcHalf(): Command = Commands.infinite { fieldHalf = if (robot.follower.pose().y() >= 72) Robot.FieldHalf.TOP else Robot.FieldHalf.BOTTOM }

    fun getHalf(): Robot.FieldHalf = this.fieldHalf

    fun getVelocity(): Double = this.currentVel

    fun targetVel(): Double = MathUtil.pidfPower(this.power)

    fun isReady(): Boolean = inTolerance && steadyTimer.milliseconds() >= steadyMs

    private fun holdPower(): Double {
        return (this.power - this.initRampVel).coerceAtLeast(0.0)
    }

    private fun waitForSpeed(): Command = Groups.race(
        Commands.waitUntil { isReady() },
        Commands.waitMs(readyTimeoutMs),
    )

    private fun targetPower(): Double = when {
        this.blockerOpen && this.firstBallGone -> {
            this.power + this.lastRampVel
        }
        else -> {
            (this.power - this.initRampVel).coerceAtLeast(0.0)
        }
    }

    private fun applyGains() {
        val comp = voltRef / volts
        robot.fireM.setVeloCoefficients(kP * comp, kI * comp, kD * comp)
        robot.fireM.setFeedforwardCoefficients(kS * comp, kV * comp)
        //robot.fireM.setFeedforwardCoefficients(kS, kV)
    }

    fun reset() {
        robot.pollenBS.set(this.servoBlock)
        robot.hoodDS.set(0.0)
    }
}