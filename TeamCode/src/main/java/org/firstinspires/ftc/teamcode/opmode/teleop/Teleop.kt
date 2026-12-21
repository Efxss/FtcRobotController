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
        var fkp: Double = 0.025
        @JvmField
        @Sorter(sort = 1)
        var fki: Double = 0.0
        @JvmField
        @Sorter(sort = 2)
        var fkd: Double = 0.0
        @JvmField
        @Sorter(sort = 3)
        var fVoltRef: Double = 12.0
        @JvmField
        @Sorter(sort = 4)
        var privateHoodAngle: Double = 0.1
        @JvmField
        @Sorter(sort = 5)
        var privateWheelPower: Double = 0.56

    }
    override val alliance = Robot.Alliance.RED
    //override val alliance = StateUtil.alliance

    override fun onInit() {
    }

    override fun onStart() {
        firingSS.calcFiring(false).schedule()
    }

    override fun onLoop() {
        //robot.follower.manual(dp)
        firingSS.apply {
            power = privateWheelPower; hoodAngle = privateHoodAngle
            kP = fkp; kI = fki; kD = fkd
            voltRef = fVoltRef
        }
        robot.follower.update()
        elapsedTime.reset()
    }
}