package org.firstinspires.ftc.teamcode.config.subSystem

import com.pedropathing.ivy.Command
import com.pedropathing.ivy.commands.Commands
import com.pedropathing.ivy.groups.Groups
import com.pedropathing.ivy.groups.Groups.sequential
import com.pedropathing.math.Pose
import com.qualcomm.robotcore.util.ElapsedTime
import com.seattlesolvers.solverslib.controller.PIDController
import com.seattlesolvers.solverslib.controller.wpilibcontroller.SimpleMotorFeedforward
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
    private var volts: Double = 0.0
    init {
        this.volts = robot.getVolts()
        robot.fireM.inverted = false
        robot.fireM.setRunMode(Motor.RunMode.RawPower)
        robot.fireM.setZeroPowerBehavior(Motor.ZeroPowerBehavior.FLOAT)
    }
    private var fieldHalf: Robot.FieldHalf = Robot.FieldHalf.TOP
    private var currentVel: Double = 0.0
    private val servoBlock: Double = 0.18
    private val servoGo: Double = 0.42
    private var distance: Double = 0.0
    private var blockerOpen: Boolean = false
    private val voltTimer: ElapsedTime = ElapsedTime()
    private lateinit var refPose: Pose
    var kP: Double = 10.0
    var kI: Double = 0.0
    var kD: Double = 0.0
    var voltRef: Double = 0.025
    var power: Double = 0.0
    var hoodAngle: Double = 0.0
    val pid: PIDController = PIDController(0.025, 0.0, 0.0)
    val feedforward: SimpleMotorFeedforward = SimpleMotorFeedforward(0.06, 0.00030, 0.0)

    fun letGo(): Command {
        return sequential(
            Commands.instant {
                robot.pollenBS.set(servoGo)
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
                if (StateUtil.isTransferFull) {
                    intakeSS.transferSpeed = robot.intakeFireFull
                } else {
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
                updateVolts()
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
                pid.setPID(this.kP,this.kI,this.kI)
                this.power = voltComp(this.power)
                setSpeed(this.power)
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

    fun updateVolts() {
        if (voltTimer.milliseconds() >= 200) {
            val reading: Double = robot.getVolts()
            if (volts > 0.0) {
                this.volts = 0.8 * this.volts + 0.2 * reading
            }
            voltTimer.reset()
        }
    }

    fun voltComp(power: Double): Double {
        return (-1.0).coerceAtLeast(1.0.coerceAtMost(power * voltRef / volts))
    }

    private fun setSpeed(output: Double) {
        val speed = 1.0 * output * robot.fireM.motorEx.motorType.achieveableMaxTicksPerSecond
        val velocity = pid.calculate(robot.fireM.correctedVelocity, speed) + feedforward.calculate(speed)
        robot.fireM.set(velocity / robot.fireM.motorEx.motorType.achieveableMaxTicksPerSecond)
    }

    fun reset() {
        robot.pollenBS.set(this.servoBlock)
        robot.hoodDS.set(0.0)
    }
}