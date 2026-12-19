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
        //robot.fireM.setVeloCoefficients(80.0, 0.0, 0.0)
        //robot.fireM.setFeedforwardCoefficients(100.0, 1.4)
    }
    private var fieldHalf: Robot.FieldHalf = Robot.FieldHalf.TOP
    private var currentVel: Double = 0.0
    private val servoBlock: Double = 0.18
    private val servoGo: Double = 0.42
    private var distance: Double = 0.0
    private var blockerOpen: Boolean = false
    private var volts: Double = 12.5
    private val voltTimer = ElapsedTime()
    private var firstBallGone: Boolean = false
    private var boost: Double = 0.0
    private var comp: Double = 0.0
    private val initRampVel = 0.28
    private val lastRampVel = 0.5
    private lateinit var refPose: Pose
    var kP: Double = 10.0
    var kI: Double = 0.0
    var kD: Double = 0.0
    var kS: Double = 100.0
    var kV: Double = 1.4
    var voltRef: Double = 12.0
    var useVoltComp: Boolean = true
    var speedTolerance: Double = 40.0
    var velAtFire: Double = 0.0
        private set
    var volleyMinVel: Double = 0.0
        private set
    var volleyBoost: Double = 0.0
    var shotDropThreshold: Double = 70.0
    var power: Double = 0.0
    var hoodAngle: Double = 0.0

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
        return sequential(
            Commands.instant { StateUtil.isFiring = true },
            Commands.instant {
                if (StateUtil.isTransferFull) { intakeSS.transferSpeed = robot.intakeFireFull } else {
                    intakeSS.transferSpeed = robot.intakeFireNonFull
                }
            },
            letGo(),
            Commands.instant { intakeSS.transferSpeed = robot.intakeDef },
        )
    }

    fun calcFiring(autoCalc: Boolean = true): Command {
        return Groups.parallel(
            Commands.infinite {
                this.currentVel = robot.fireM.correctedVelocity
                if (blockerOpen) {
                    volleyMinVel = volleyMinVel.coerceAtMost(this.currentVel)
                    if (targetVel() - this.currentVel > shotDropThreshold) firstBallGone = true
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
                //applyGains()
                // TODO() REMOVE THIS IS TEMP CODE
                robot.fireM.setVeloCoefficients(kP, kI, kD)
                robot.fireM.setFeedforwardCoefficients(kS, kV)
                // TODO() END
                robot.fireM.set(targetPower())
                //this.power *= (voltRef / volts)
                //robot.fireM.set(this.power)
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

    fun getVolts(): Double = this.volts

    private fun targetPower(): Double = when {
        !StateUtil.isFiring -> (this.power - this.initRampVel) * (voltRef / volts)
        this.blockerOpen && this.firstBallGone -> (this.power + this.lastRampVel) * (voltRef / volts)
        else -> (this.power) * (voltRef / volts)
    }

    private fun applyGains() {
        if (this.voltTimer.milliseconds() >= 20.0) {
            this.volts = robot.getVolts().coerceAtLeast(8.0)
            this.voltTimer.reset()
        }
        this.comp = if (useVoltComp) voltRef / volts else 1.0
        robot.fireM.setVeloCoefficients(kP, kI, kD)
        robot.fireM.setFeedforwardCoefficients(kS, kV * comp)
    }

    fun reset() {
        robot.pollenBS.set(this.servoBlock)
        robot.hoodDS.set(0.0)
    }
}