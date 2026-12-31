package org.firstinspires.ftc.teamcode.opmode.util

import com.pedropathing.ivy.Scheduler
import com.qualcomm.robotcore.eventloop.opmode.OpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import org.firstinspires.ftc.teamcode.config.Robot
import org.firstinspires.ftc.teamcode.config.subSystem.HubSS

@TeleOp(group = "Util", name = "Turret Reset")
class TurretResetUtil : OpMode() {
    lateinit var robot: Robot
    lateinit var hubSS: HubSS
    override fun init() {
        robot = Robot(hardwareMap)
        robot.initPanels()
        robot.turret.reset()
        Scheduler.reset()
        robot.panels?.apply {
            addLine("INIT STARTED MAKE SURE THE TURRET IN ALIGNED WITH THE PIN AS THIS WILL BE SET AS THE 0 POINT")
            update(telemetry)
        }
    }

    override fun init_loop() {
        hubSS.clearCache()
    }

    override fun loop() {
        hubSS.clearCache()
        robot.turret.reset()
        robot.panels?.apply {
            addLine("LOOP STARTED MAKE SURE THE TURRET IN ALIGNED WITH THE PIN AS THIS WILL BE SET AS THE 0 POINT")
            update(telemetry)
        }
    }
}