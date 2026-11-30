package org.firstinspires.ftc.teamcode.opmode.auto.red

import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import org.firstinspires.ftc.teamcode.config.Robot
import org.firstinspires.ftc.teamcode.opmode.auto.OneFire

@Autonomous(group = "Red Auto", name = "One Fire Park Red"/*, preselectTeleOp = "Teleop"*/)
class RedOneFire : OneFire(alliance = Robot.Alliance.RED) {
}