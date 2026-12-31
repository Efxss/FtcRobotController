package org.firstinspires.ftc.teamcode.config.subSystem

import com.pedropathing.ivy.Command
import com.pedropathing.ivy.commands.Commands
import org.firstinspires.ftc.teamcode.config.Robot

class FlowerDSS(
    private val robot: Robot
) {
    private val servoBack = 0.0
    private val servoGo = 0.42
    private val servoTwoOffset = 0.007

    init {
        robot.flowerDS1.inverted = false
        robot.flowerDS2.inverted = true
        robot.flowerDS1.set(this.servoBack)
        robot.flowerDS2.set(this.servoBack + this.servoTwoOffset)
    }

    fun down(): Command = Commands.instant {
        robot.flowerDS1.set(this.servoGo)
        robot.flowerDS2.set(this.servoGo + this.servoTwoOffset)
    }

    fun back(): Command = Commands.instant {
        robot.flowerDS1.set(this.servoBack)
        robot.flowerDS2.set(this.servoBack + this.servoTwoOffset)
    }
}