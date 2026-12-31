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
import org.firstinspires.ftc.teamcode.config.pedroPathing.Constants

open class TwoTip(override val alliance: Robot.Alliance) : AutoOpMode() {
    lateinit var bottomCellStartWall: Pose
    override fun onInit() {
        if (alliance == Robot.Alliance.BLUE) {
            robot.p = PoseFactory.degrees().mirrorX(70.75).mirrorY(70.75)
        }
        bottomCellStartWall = robot.p.of(37.4, 9.0, 180.0)
        robot.follower.setPose(bottomCellStartWall)
    }

    override fun onStart() {
        Scheduler.schedule(runAuto())
    }

    override fun onLoop() {
    }

    fun runAuto(): Command {
        val bottomSpikeSpeed: Command = Command.build()
            .setDone { robot.follower.completion() >= 0.4 }
            .setEnd { Constants.foresightConfig.maxPathSpeed.set(0.2) }
        val initShotPower: Command = Command.build()
            .setExecute { firingSS.power += 0.4 }
            .setEnd {}
        val bottomSpike = robot.p.of(9.0, 9.0, 180.0)
        val bottomSpikeScore = robot.p.of(34.0233, 119.27, 90.0)
        val bottomSpikeScoreSegment1Heading = robot.p.of(34.0233, 119.27, 180.0)
        val bottomSpikeScoreSegment2Start = robot.p.of(34.0233, 119.27, 180.0)
        val bottomSpikeScoreSegment2End = robot.p.of(34.0233, 119.27, 90.0)
        val bottomSpikeScoreSegment3Heading = robot.p.of(34.0233, 119.27, 90.0)

        val topFlowerOut = robot.p.of(48.6, 120.5, 90.0)
        val topFlower = robot.p.of(48.6, 126.0, 90.0)

        val bottomFlowerOut = robot.p.of(28.0, 47.0, 180.0)
        val bottomFlowerOutControl1 = robot.p.of(22.972, 80.6709, 0.0)
        val bottomFlowerOutSegment1Heading = robot.p.of(28.0, 47.0, 90.0)
        val bottomFlowerOutSegment2Start = robot.p.of(28.0, 47.0, 90.0)
        val bottomFlowerOutSegment2End = robot.p.of(28.0, 47.0, 180.0)
        val bottomFlowerOutSegment3Heading = robot.p.of(28.0, 47.0, 180.0)
        val bottomFlower = robot.p.of(14.75, 47.0, 180.0)

        val bottomFlowerScore = robot.p.of(37.6167, 122.6025, -90.0)
        val bottomFlowerScoreSegment1Start = robot.p.of(37.6167, 122.6025, 180.0)
        val bottomFlowerScoreSegment1End = robot.p.of(37.6167, 122.6025, 270.0)
        val bottomFlowerScoreSegment2Heading = robot.p.of(37.6167, 122.6025, 270.0)

        val loadingZone = robot.p.of(13.6883, 89.4902, 0.0)
        val loadingZoneControl1 = robot.p.of(39.8653, 83.6959, 0.0)

        fun bottomSpike(): Path = Paths.line(bottomCellStartWall, bottomSpike).constant(bottomSpike)

        fun bottomSpikeScore(): Path = Paths.line(bottomSpike, bottomSpikeScore).heading(Interpolator.piecewise().until(0.2, Interpolator.constant(bottomSpikeScoreSegment1Heading)).until(0.98, Interpolator.linear(bottomSpikeScoreSegment2Start, bottomSpikeScoreSegment2End)).until(1.0, Interpolator.constant(bottomSpikeScoreSegment3Heading)))

        fun topFlowerOut(): Path = Paths.line(bottomSpikeScore, topFlowerOut).constant(topFlowerOut)

        fun topFlower(): Path = Paths.line(topFlowerOut, topFlower).constant(topFlower)

        fun bottomFlowerOut(): Path = Paths.curve(topFlower, bottomFlowerOutControl1, bottomFlowerOut).heading(Interpolator.piecewise().until(0.5, Interpolator.constant(bottomFlowerOutSegment1Heading)).until(0.98, Interpolator.linear(bottomFlowerOutSegment2Start, bottomFlowerOutSegment2End)).until(1.0, Interpolator.constant(bottomFlowerOutSegment3Heading)))

        fun bottomFlower(): Path = Paths.line(bottomFlowerOut, bottomFlower).constant(bottomFlower)

        fun bottomFlowerScore(): Path = Paths.line(bottomFlower, bottomFlowerScore).heading(Interpolator.piecewise().until(0.25, Interpolator.linear(bottomFlowerScoreSegment1Start, bottomFlowerScoreSegment1End)).until(1.0, Interpolator.constant(bottomFlowerScoreSegment2Heading)))

        fun loadingZone(): Path = Paths.curve(bottomFlowerScore, loadingZoneControl1, loadingZone).constant(loadingZone)

        return Groups.sequential(
            Commands.instant { intakeSS.intakeSpeed = robot.intakeDef; intakeSS.transferSpeed = robot.intakeFull; Constants.foresightConfig.maxPathSpeed.set(1.0); initShotPower.schedule(); isStuckUpdate().schedule() },
            Commands.waitMs(2000.0),
            firingSS.execFiring(),
            Commands.instant { intakeSS.intakeSpeed = robot.intakeDef; intakeSS.transferSpeed = robot.transferDef; Constants.foresightConfig.maxPathSpeed.set(0.5); initShotPower.cancel() },
            PedroCommands.follow(robot.follower, bottomSpike())
                .with(bottomSpikeSpeed),
            Commands.waitMs(1000.0),
            Commands.instant { Constants.foresightConfig.maxPathSpeed.set(1.0) },
            PedroCommands.follow(robot.follower, bottomSpikeScore()),
            firingSS.execFiring(),
            Groups.parallel(
                PedroCommands.follow(robot.follower, topFlowerOut()),
                flowerDSS.down()
            ),
            Commands.instant { intakeSS.intakeSpeed = robot.intakeDef; intakeSS.transferSpeed = robot.transferDef },
            followToStuck(robot.follower, topFlower()
                .with(Constants.foresightConfig.maxPathSpeed.at(0.5))),
            Commands.waitMs(2000.0),
            Groups.sequential(
                PedroCommands.follow(robot.follower, Paths.line(robot.follower.pose(), Pose((topFlower.x() - 5), topFlower.y(), topFlower.heading()))),
                PedroCommands.follow(robot.follower, Paths.line(robot.follower.pose(), Pose((topFlower.x() + 5), topFlower.y(), topFlower.heading()))),
            ),
            Commands.instant { intakeSS.intakeSpeed = robot.intakeDef; intakeSS.transferSpeed = robot.intakeFull },
            firingSS.execFiring(),
            Groups.parallel(
                flowerDSS.down(),
                PedroCommands.follow(robot.follower, bottomFlowerOut()),
            ),
            Commands.instant { intakeSS.intakeSpeed = robot.intakeDef; intakeSS.transferSpeed = robot.transferDef },
            followToStuck(robot.follower, bottomFlower()
                .with(Constants.foresightConfig.maxPathSpeed.at(0.5))),
            Commands.waitMs(2000.0),
            Groups.sequential(
                PedroCommands.follow(robot.follower, Paths.line(robot.follower.pose(), Pose((bottomFlower.x() - 5), bottomFlower.y(), bottomFlower.heading()))),
                PedroCommands.follow(robot.follower, Paths.line(robot.follower.pose(), Pose((bottomFlower.x() + 5), bottomFlower.y(), bottomFlower.heading()))),
            ),
            Groups.parallel(
                PedroCommands.follow(robot.follower, bottomFlowerScore()),
                Groups.sequential(
                    Commands.waitMs(750.0),
                    flowerDSS.back(),
                    Commands.instant { intakeSS.intakeSpeed = robot.intakeDef; intakeSS.transferSpeed = robot.intakeFull }
                ),
            ),
            Commands.waitMs(75.0),
            firingSS.execFiring(),
            Commands.instant { intakeSS.intakeSpeed = robot.intakeDef; intakeSS.transferSpeed = robot.transferDef; Constants.foresightConfig.maxPathSpeed.set(1.0) },
            Groups.parallel(
                PedroCommands.follow(robot.follower, loadingZone()),
                flowerDSS.back(),
            )
        )
    }
}