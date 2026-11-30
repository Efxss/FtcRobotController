package org.firstinspires.ftc.teamcode.opmode.auto.blue

import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import org.firstinspires.ftc.teamcode.config.Robot
import org.firstinspires.ftc.teamcode.opmode.auto.TwoTip

@Autonomous(group = "Blue Auto", name = "Two Tip Park Blue"/*, preselectTeleOp = "Teleop"*/)
class BlueTwoTip : TwoTip(alliance = Robot.Alliance.BLUE) {
}
