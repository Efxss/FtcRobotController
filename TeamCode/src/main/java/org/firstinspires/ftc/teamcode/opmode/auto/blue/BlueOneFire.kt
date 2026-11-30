package org.firstinspires.ftc.teamcode.opmode.auto.blue

import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import org.firstinspires.ftc.teamcode.config.Robot
import org.firstinspires.ftc.teamcode.opmode.auto.OneFire

@Autonomous(group = "Blue Auto", name = "One Fire Park Blue"/*, preselectTeleOp = "Teleop"*/)
class BlueOneFire : OneFire(alliance = Robot.Alliance.BLUE) {
}