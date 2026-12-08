package org.firstinspires.ftc.teamcode.config.subSystem

import com.pedropathing.api.Paths
import com.pedropathing.ivy.Command
import com.pedropathing.ivy.commands.Commands
import com.pedropathing.ivy.groups.Groups
import com.pedropathing.ivy.groups.Groups.sequential
import com.pedropathing.ivy.pedro.PedroCommands
import com.pedropathing.math.Pose
import com.qualcomm.robotcore.util.ElapsedTime
import com.seattlesolvers.solverslib.hardware.motors.Motor
import com.seattlesolvers.solverslib.util.MathUtils
import com.seattlesolvers.solverslib.util.Timing
import org.firstinspires.ftc.teamcode.config.Robot
import org.firstinspires.ftc.teamcode.config.util.MathUtil
import org.firstinspires.ftc.teamcode.config.util.StateUtil
import kotlin.math.abs

class FiringSS(
    private val robot: Robot,
    private val alliance: Robot.Alliance,
    private val intakeSS: IntakeSS,
) {
    init {
        robot.fireM.inverted = true
        robot.fireM.setRunMode(Motor.RunMode.VelocityControl)
        robot.fireM.setZeroPowerBehavior(Motor.ZeroPowerBehavior.FLOAT)
    }
    private var fieldHalf: Robot.FieldHalf = Robot.FieldHalf.TOP
    private var currentVel: Double = 0.0
    private val servoBlock: Double = 0.18
    private val servoGo: Double = 0.42
    private val lastBallTimer: Timing.Timer = Timing.Timer(80, java.util.concurrent.TimeUnit.MILLISECONDS)
    private var distance: Double = 0.0
    private var lastBallBool: Boolean = false
    private var blockerOpen: Boolean = false
    private var volts: Double = 12.5
    private val voltTimer = ElapsedTime()
    private var firstBallGone: Boolean = false
    private lateinit var refPose: Pose
    var kP: Double = 1.0
    var kI: Double = 0.0
    var kD: Double = 0.0
    var kS: Double = 100.0
    var kV: Double = 1.4
    var voltRef: Double = 12.5
    var useVoltComp: Boolean = true
    var speedTolerance: Double = 40.0
    var velAtFire: Double = 0.0
        private set
    var volleyMinVel: Double = 0.0
        private set
    var volleyBoost: Double = 0.0
    var shotDropThreshold: Double = 60.0
    var power: Double = 0.0
    var hoodAngle: Double = 0.0

    fun letGo(): Command {
        return sequential(
            Commands.instant {
                robot.pollenBS.set(servoGo)
                velAtFire = currentVel
                volleyMinVel = currentVel
                firstBallGone = false
                lastBallTimer.start()
                blockerOpen = true
            },
            Commands.waitMs(500.0), // Was 1000
            Commands.instant {
                robot.pollenBS.set(servoBlock)
                blockerOpen = false
            },
            Commands.instant { StateUtil.isFiring = false },
        ).requiring(robot.pollenBS)
    }

    fun execFiring(autoTurn: Boolean = true): Command {
        fun turnFun(): Command {
            fun turning(): Command { return Commands.instant { StateUtil.isTurning = true } }
            fun stop(): Command = Commands.instant { robot.follower.stop() }
            fun notTurning(): Command {
                return Command.build()
                    .setDone {
                        val error = MathUtils.normalizeRadians(
                            robot.follower.pose().heading() -
                                    MathUtil.cellRadian(robot.follower.pose(), this.fieldHalf, this.alliance, this.robot),
                            false
                        )
                        abs(error) < Math.toRadians(3.0)
                    }
                    .setEnd { StateUtil.isTurning = false }
            }
            fun turn(): Command = Commands.lazy {
                val cur = robot.follower.pose()
                val heading = MathUtil.cellRadian(cur, this.fieldHalf, this.alliance, this.robot)
                //val target = Pose(cur.x() + 0.1, cur.y(), heading)
                val target = Pose(cur.x() + 0.0001, cur.y(), heading)
                PedroCommands.follow(
                    robot.follower,
                    Paths.line(cur, target).constant(target)
                )
            }
            return sequential(turning(), stop(), Groups.deadline(notTurning(), turn()))
        }
        return if (autoTurn) {
            sequential(
                Commands.instant { StateUtil.isFiring = true },
                Commands.instant {
                    if (StateUtil.isIntakeFull) { intakeSS.speed = robot.intakeFireFull } else {
                        intakeSS.speed = robot.intakeFireNonFull
                    }
                },
                turnFun(),
                letGo(),
                Commands.waitMs(150.0),
                Commands.instant { intakeSS.speed = robot.intakeDef },
            )
        } else {
            sequential(
                Commands.instant { StateUtil.isFiring = true },
                Commands.instant {
                    if (StateUtil.isIntakeFull) { intakeSS.speed = robot.intakeFireFull } else {
                        intakeSS.speed = robot.intakeFireNonFull
                    }
                },
                letGo(),
                Commands.waitMs(150.0),
                Commands.instant { intakeSS.speed = robot.intakeDef },
            )
        }
    }

    fun calcFiring(autoCalc: Boolean = true): Command {
        return Commands.infinite {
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
                //robot.turret.calcTurret(Math.toDegrees(MathUtil.cellRadian(robot.follower.pose(), this.fieldHalf, this.alliance, this.robot)).toInt())
                distance = robot.follower.pose().distance(refPose)
                this.power = robot.fireTab.get(distance).coerceIn(0.0, 1.0)
                this.hoodAngle = robot.fireHoodTab.get(distance).coerceIn(0.0, 1.0)
            }
            robot.hoodDS.set(this.hoodAngle)
            applyGains()
            val boost = if (blockerOpen && firstBallGone) volleyBoost else 0.0
            robot.fireM.set(this.power + boost)
        }
    }

    fun calcHalf(): Command = Commands.infinite { fieldHalf = if (robot.follower.pose().y() >= 72) Robot.FieldHalf.TOP else Robot.FieldHalf.BOTTOM }

    fun getHalf(): Robot.FieldHalf = this.fieldHalf

    fun getVelocity(): Double = this.currentVel

    fun targetVel(): Double = MathUtil.pidfPower(this.power)

    fun atSpeed(): Boolean = this.power != 0.0 && abs(targetVel() - this.currentVel) <= this.speedTolerance

    fun getVolts(): Double = this.volts

    private fun applyGains() {
        if (this.voltTimer.milliseconds() >= 200.0) {
            this.volts = robot.getVolts().coerceAtLeast(8.0)
            this.voltTimer.reset()
        }
        val comp = if (useVoltComp) voltRef / volts else 1.0
        robot.fireM.setVeloCoefficients(kP, kI, kD)
        robot.fireM.setFeedforwardCoefficients(kS * comp, kV * comp)
    }

    fun reset() {
        robot.pollenBS.set(this.servoBlock)
        robot.hoodDS.set(0.0)
    }
}