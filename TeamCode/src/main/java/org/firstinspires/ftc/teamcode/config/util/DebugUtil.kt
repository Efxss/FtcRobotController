package org.firstinspires.ftc.teamcode.config.util

import com.bylazar.telemetry.TelemetryManager
import com.pedropathing.follower.Follower
import com.qualcomm.robotcore.hardware.Gamepad
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit
import org.firstinspires.ftc.teamcode.config.Robot
import org.firstinspires.ftc.teamcode.config.subSystem.FiringSS
import org.firstinspires.ftc.teamcode.config.subSystem.IntakeSS

class DebugUtil(
    private val panels: TelemetryManager?
) {
    fun showAllDebugAuto(
        follower: Follower,
        alliance: Robot.Alliance,
        runtime: Double,
        robot: Robot
    ) {
        panels?.apply {
            addLine("=== PedroPathing ===")
            addData("Follower Pose X", follower.pose().x())
            addData("Follower Pose Y", follower.pose().y())
            addData("Follower Heading", Math.toDegrees(follower.pose().heading()))
            addData("Follower Distance Remaining", follower.remainingDistance())
            addData("Follower IsBusy", follower.isBusy)
            addData("Dist To Bottom Red Cell", follower.pose().distance(robot.bottomRedRefPose))
            addData("Dist To Top Red Cell", follower.pose().distance(robot.topRedRefPose))
            addData("Dist To Bottom Blue Cell", follower.pose().distance(robot.bottomBlueRefPose))
            addData("Dist To Top Blue Cell", follower.pose().distance(robot.topBlueRefPose))
            addLine("")
            //addLine("=== HardWare ===")
            //addData("Turret Deg", robot.turret.currentDeg)
            addLine("=== OpMode ===")
            addData("Volts", robot.getVolts())
            addData("runtime", runtime)
            addData("Alliance", alliance.name)
        }
    }

    fun showAllDebugTeleop(
        follower: Follower,
        alliance: Robot.Alliance,
        runtime: Double,
        gamepad: Gamepad,
        fieldHalf: Robot.FieldHalf,
        firingSS: FiringSS,
        intakeSS: IntakeSS,
        flowerState: Int,
        loopTimes: Double,
        robot: Robot,
    ) {
        panels?.apply {
            addLine("=== PedroPathing ===")
            addData("Follower Pose X", follower.pose().x())
            addData("Follower Pose Y", follower.pose().y())
            addData("Follower Heading", Math.toDegrees(follower.pose().heading()))
            addData("Deg To Cell", Math.toDegrees(MathUtil.cellRadian(follower.pose(), fieldHalf, alliance, robot)))
            addData("X Velocity", robot.follower.velocity().vx)
            addData("Dist To Bottom Red Cell", follower.pose().distance(robot.bottomRedRefPose))
            addLine("")
            addLine("=== HardWare ===")
            addData("Ball Sensor Distance", robot.ballSensor.getDistance(DistanceUnit.MM))
            addData("Intake Real Speed", robot.intakeM.velocity)
            //addData("Intake Wanted Speed", intakeSS.intakeSpeed)
            //addData("Intake Amps", robot.intakeM.motorEx.getCurrent(CurrentUnit.MILLIAMPS))
            addData("Transfer Real Speed", robot.transferM.velocity)
            //addData("Transfer Wanted Speed", intakeSS.transferSpeed)
            addData("Transfer Amps", robot.transferM.motorEx.getCurrent(CurrentUnit.MILLIAMPS))
            addData("Is Firing", StateUtil.isFiring)
            addData("Turret Deg", robot.turret.currentDeg)
            //addData("Turret Motor Ticks", robot.turretM.currentPosition)
            //addData("Turret Target Deg", robot.turret.targetDeg)
            addData("Turret Target Ticks", robot.turret.targetTicks)
            addData("Turret At Target", robot.turretM.atTargetPosition())
            //addData("Flower 1 Position", robot.flowerDS1.rawPosition)
            //addData("Flower 2 Position", robot.flowerDS2.rawPosition)
            //addData("Flower State", flowerState)
            //addData("is Transfer Full", StateUtil.isTransferFull)
            addData("Shooter Speed", robot.fireM.velocity)
            addData("firing Speed", firingSS.power)
            addData("Shooter Target", firingSS.targetVel())
            addData("Shooter Corrected Velocity", firingSS.getVelocity())
            addData("Shooter Output", robot.fireM.motorEx.power)
            //addData("Shooter Amps", robot.fireM.motorEx.getCurrent(CurrentUnit.MILLIAMPS))
            //addData("Shooter Velocity", firingSS.getVelocity())
            //addData("Shooter PIDF Calc", firingSS.power)
            //addLine("")
            //addLine("=== Gamepad ===")
            //addData("Left Stick X", gamepad.left_stick_x)
            //addData("Left Stick Y", gamepad.left_stick_y)
            //addData("Right Stick X", gamepad.right_stick_x)
            //addData("Left Bumper", gamepad.left_bumper)
            //addData("Right Bumper", gamepad.right_bumper)
            addLine("")
            addLine("=== OpMode ===")
            addData("runtime", runtime)
            addData("Loop Times", loopTimes)
            addData("Field Half", fieldHalf.name)
            addData("Alliance", alliance.name)
        }
    }

    fun showInit() {
        panels?.addLine("Init Started")
        panels?.addLine("Make Sure You Ran The Turret Reset Script Or The Turret Might Not Work")
    }
    fun update(telemetry: org.firstinspires.ftc.robotcore.external.Telemetry) {
        panels?.update(telemetry)
    }
}