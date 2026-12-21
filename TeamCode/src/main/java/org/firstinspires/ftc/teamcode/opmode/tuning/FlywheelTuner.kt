package org.firstinspires.ftc.teamcode.opmode.tuning

import com.bylazar.configurables.annotations.Configurable
import com.pedropathing.ivy.Scheduler
import com.qualcomm.robotcore.eventloop.opmode.OpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import org.firstinspires.ftc.teamcode.config.Robot
import org.firstinspires.ftc.teamcode.config.subSystem.FiringSS
import org.firstinspires.ftc.teamcode.config.subSystem.FlywheelTunerSS
import org.firstinspires.ftc.teamcode.config.subSystem.HubSS
import org.firstinspires.ftc.teamcode.config.subSystem.IntakeSS
import org.firstinspires.ftc.teamcode.config.util.StateUtil

@Configurable
@TeleOp(name = "Flywheel PIDSV Tuner", group = "Tuning")
class FlywheelTuner : OpMode() {
    companion object {
        @JvmField
        var targetPower: Double = 0.7
    }

    private lateinit var robot: Robot
    private lateinit var hubSS: HubSS
    private lateinit var tunerSS: FlywheelTunerSS

    override fun init() {
        robot = Robot(hardwareMap)
        robot.initPanels()
        Scheduler.reset()
        hubSS = HubSS(hardwareMap)
        FiringSS(robot, StateUtil.alliance, IntakeSS(robot)).reset()
        robot.panels?.addLine("take everything out of the robot and stay clear of the robot")
        robot.panels?.addLine("press start to tune circle to stop it")
        robot.panels?.update(telemetry)
    }

    override fun start() {
        tunerSS = FlywheelTunerSS(robot, targetPower)
        Scheduler.schedule(tunerSS.tune())
    }

    override fun loop() {
        hubSS.clearCache()
        Scheduler.execute()

        if (gamepad1.circleWasPressed()) tunerSS.stop()
        if (gamepad1.crossWasPressed() && tunerSS.stage == FlywheelTunerSS.Stage.DONE) tunerSS.test().schedule()

        tunerSS.showDebug(robot.panels)
        robot.panels?.addLine("circle = stop; cross = test the gains when done")
        robot.panels?.update(telemetry)
    }

    override fun stop() {
        if (::tunerSS.isInitialized) tunerSS.stop()
    }
}
