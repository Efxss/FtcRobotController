package org.firstinspires.ftc.teamcode.opmode.teleop

import com.bylazar.configurables.annotations.Configurable
import com.bylazar.configurables.annotations.Sorter
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import org.firstinspires.ftc.teamcode.config.Robot
import org.firstinspires.ftc.teamcode.config.customOpMode.TeleOpMode

@Configurable
@TeleOp
class Teleop : TeleOpMode() {
    companion object {
        @JvmField
        @Sorter(sort = 0)
        var fkp: Double = 8.0
        @JvmField
        @Sorter(sort = 1)
        var fki: Double = 0.0
        @JvmField
        @Sorter(sort = 2)
        var fkd: Double = 0.0
        @JvmField
        @Sorter(sort = 3)
        var fks: Double = 100.0
        @JvmField
        @Sorter(sort = 4)
        var fkv: Double = 1.4
        @JvmField
        @Sorter(sort = 5)
        var fVoltRef: Double = 12.5
        @JvmField
        @Sorter(sort = 6)
        var fUseVoltComp: Boolean = true
        @JvmField
        @Sorter(sort = 7)
        var fSpeedTolerance: Double = 40.0
        @JvmField
        @Sorter(sort = 8)
        var privateHoodAngle: Double = 0.1
        @JvmField
        @Sorter(sort = 9)
        var privateWheelPower: Double = 0.0
        @JvmField
        @Sorter(sort = 10)
        var fVolleyBoost: Double = 0.08
        @JvmField
        @Sorter(sort = 11)
        var fShotDropThreshold: Double = 80.0

    }
    override val alliance = Robot.Alliance.RED
    //override val alliance = StateUtil.alliance

    override fun onInit() {
    }

    override fun onStart() {
        firingSS.calcFiring(false).schedule()
    }

    override fun onLoop() {
        //if (!StateUtil.isTurning || StateUtil.isFiring && gamepad1.rightBumperWasPressed()) {
        //    robot.follower.manual(dp)
        //    //ManualDrive.driveOrHold(robot.follower, dp) // Do this to make it so when you stop holding the stick it holds position
        //}
        firingSS.hoodAngle = privateHoodAngle
        firingSS.power = privateWheelPower
        firingSS.apply {
            kP = fkp; kI = fki; kD = fkd
            kS = fks; kV = fkv
            voltRef = fVoltRef
            useVoltComp = fUseVoltComp
            speedTolerance = fSpeedTolerance
            volleyBoost = fVolleyBoost
            shotDropThreshold = fShotDropThreshold
        }
        robot.follower.update()
        elapsedTime.reset()
    }
}