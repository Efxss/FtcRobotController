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
        var privateHoodAngle: Double = 0.1
        @JvmField
        @Sorter(sort = 1)
        var privateWheelPower: Double = 0.53

    }
    override val alliance = Robot.Alliance.RED
    //override val alliance = StateUtil.alliance

    override fun onInit() {
    }

    override fun onStart() {
        firingSS.calcFiring(true).schedule()
    }

    override fun onLoop() {
        //robot.follower.manual(dp)
        //firingSS.apply {
        //    power = privateWheelPower; hoodAngle = privateHoodAngle
        //}
        robot.follower.update()
        elapsedTime.reset()
    }
}