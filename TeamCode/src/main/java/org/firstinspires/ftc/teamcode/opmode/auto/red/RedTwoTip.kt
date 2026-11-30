package org.firstinspires.ftc.teamcode.opmode.auto.red

import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import org.firstinspires.ftc.teamcode.config.Robot
import org.firstinspires.ftc.teamcode.opmode.auto.TwoTip

@Autonomous(group = "Red Auto", name = "Two Tip Park Red"/*, preselectTeleOp = "Teleop"*/)
class RedTwoTip : TwoTip(alliance = Robot.Alliance.RED) {
}