package org.firstinspires.ftc.teamcode.opmode.teleop

import com.bylazar.configurables.annotations.Configurable
import com.bylazar.configurables.annotations.Sorter
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import org.firstinspires.ftc.teamcode.config.Robot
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
        var fkf: Double = 0.0004
        @JvmField
        @Sorter(sort = 4)
        var privateHoodAngle: Double = 0.1
        @JvmField
        @Sorter(sort = 5)
        var privateWheelPower: Double = 0.78
        @JvmField
        @Sorter(sort = 6)
        var privateIntakeFire: Double = 0.3
        @JvmField
        @Sorter(sort = 7)
        var ledColor: Robot.LEDColor = Robot.LEDColor.GREEN
    }
    override val alliance = Robot.Alliance.BLUE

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
        //when (ledColor) {
        //    Robot.LEDColor.GREEN -> robot.led.green()
        //    Robot.LEDColor.RED -> robot.led.red()
        //    Robot.LEDColor.ORANGE -> robot.led.orange()
        //    Robot.LEDColor.YELLOW -> robot.led.yellow()
        //    Robot.LEDColor.SAGE -> robot.led.sage()
        //    Robot.LEDColor.AZURE -> robot.led.azure()
        //    Robot.LEDColor.BLUE -> robot.led.blue()
        //    Robot.LEDColor.INDIGO -> robot.led.indigo()
        //    Robot.LEDColor.VIOLET -> robot.led.violet()
        //    Robot.LEDColor.WHITE -> robot.led.white()
        //}
        //firingSS.hoodAngle = privateHoodAngle
        //firingSS.power = privateWheelPower
        //robot.intakeFire = privateIntakeFire
        //robot.fireMPIDF.setPIDF(fkp, fki, fkd, fkf)
        robot.follower.update()
        elapsedTime.reset()
    }
}