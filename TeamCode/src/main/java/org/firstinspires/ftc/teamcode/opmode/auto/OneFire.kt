package org.firstinspires.ftc.teamcode.opmode.auto

import com.pedropathing.api.Paths
import com.pedropathing.api.PoseFactory
import com.pedropathing.ivy.Command
import com.pedropathing.ivy.Scheduler
import com.pedropathing.ivy.commands.Commands
import com.pedropathing.ivy.groups.Groups
import com.pedropathing.ivy.pedro.PedroCommands
import com.pedropathing.math.Pose
import com.pedropathing.paths.Path
import com.pedropathing.paths.interpolator.Interpolator
import org.firstinspires.ftc.teamcode.config.Robot
import org.firstinspires.ftc.teamcode.config.customOpMode.AutoOpMode

open class OneFire(override val alliance: Robot.Alliance) : AutoOpMode() {
    lateinit var topCellStartWall: Pose
    override fun onInit() {
        if (alliance == Robot.Alliance.BLUE) {
            robot.p = PoseFactory.degrees().mirrorX(70.75).mirrorY(70.75)
        }
        topCellStartWall = robot.p.of(62.5, 133.5, 90.0)
        robot.follower.setPose(topCellStartWall)
    }

    override fun onStart() {
        Scheduler.schedule(runAuto())
    }

    override fun onLoop() {
    }

    fun runAuto(): Command {
        val loadingZone = robot.p.of(12.4106, 122.1179, 0.0)
        val loadingZoneControl1 = robot.p.of(58.9575, 113.636, 0.0)
        val loadingZoneSegment1Heading = robot.p.of(12.4106, 122.1179, 270.0)
        val loadingZoneSegment2Start = robot.p.of(12.4106, 122.1179, 270.0)
        val loadingZoneSegment2End = robot.p.of(12.4106, 122.1179, 0.0)
        val loadingZoneSegment3Heading = robot.p.of(12.4106, 122.1179, 0.0)

        fun loadingZone(): Path = Paths.curve(topCellStartWall, loadingZoneControl1, loadingZone).heading(Interpolator.piecewise().until(0.2008, Interpolator.constant(loadingZoneSegment1Heading)).until(0.9855, Interpolator.linear(loadingZoneSegment2Start, loadingZoneSegment2End)).until(1.0, Interpolator.constant(loadingZoneSegment3Heading)))

        return Groups.sequential(
            Commands.instant { intakeSS.intakeSpeed = robot.intakeFull; intakeSS.transferSpeed = robot.intakeFull },
            Commands.waitMs(5000.0),
            firingSS.execFiring(),
            Groups.parallel(
                PedroCommands.follow(robot.follower, loadingZone()),
                flowerDSS.back(),
                Commands.instant {
                    listOf(firingSS.calcFiring(), firingSS.execFiring(), intakeSS.runIntake()).forEach { it.cancel() }
                }
            )
        )
    }
}