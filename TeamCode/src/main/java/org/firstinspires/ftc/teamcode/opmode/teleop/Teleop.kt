package org.firstinspires.ftc.teamcode.opmode.teleop

import com.bylazar.configurables.annotations.Configurable
import com.bylazar.configurables.annotations.Sorter
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import org.firstinspires.ftc.teamcode.config.customOpMode.TeleOpMode
import org.firstinspires.ftc.teamcode.config.util.StateUtil

@Configurable
@TeleOp
class Teleop : TeleOpMode() {
    companion object {
        @JvmField
        @Sorter(sort = 0)
        var fkp: Double = 0.04
        @JvmField
        @Sorter(sort = 1)
        var fki: Double = 0.0
        @JvmField
        @Sorter(sort = 2)
        var fkd: Double = 0.0004
        @JvmField
        @Sorter(sort = 3)
        var fks: Double = 0.0
        @JvmField
        @Sorter(sort = 4)
        var fkv: Double = 0.0
        @JvmField
        @Sorter(sort = 5)
        var fka: Double = 0.0
        @JvmField
        @Sorter(sort = 6)
        var privateHoodAngle: Double = 0.1
        @JvmField
        @Sorter(sort = 7)
        var privateWheelPower: Double = 0.78
    }
    //override val alliance = Robot.Alliance.RED
    override val alliance = StateUtil.alliance

    override fun onInit() {
    }

    override fun onStart() {
        firingSS.calcFiring(true).schedule()
    }

    override fun onLoop() {
        if (!StateUtil.isTurning || StateUtil.isFiring && gamepad1.rightBumperWasPressed()) {
            robot.follower.manual(dp)
            //ManualDrive.driveOrHold(robot.follower, dp) // Do this to make it so when you stop holding the stick it holds position
        }
        //firingSS.hoodAngle = privateHoodAngle
        //firingSS.power = privateWheelPower
        robot.fireM.setVeloCoefficients(fkp, fki, fkd)
        robot.fireM.setFeedforwardCoefficients(fks, fkv, fka)
        robot.follower.update()
        elapsedTime.reset()
    }
}