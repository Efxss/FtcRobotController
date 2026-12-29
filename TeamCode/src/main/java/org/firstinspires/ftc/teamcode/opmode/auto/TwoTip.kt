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
import org.firstinspires.ftc.teamcode.config.util.StateUtil

open class TwoTip(override val alliance: Robot.Alliance) : AutoOpMode() {
    lateinit var bottomCellStartWall: Pose
    override fun onInit() {
        if (alliance == Robot.Alliance.BLUE) {
            robot.p = PoseFactory.degrees().mirrorX(70.75).mirrorY(70.75)
        }
        bottomCellStartWall = robot.p.of(31.8, 9.0, 180.0)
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
        val bottomSpike = robot.p.of(9.0, 9.0, 180.0)
        val bottomSpikeScore = robot.p.of(34.0233, 119.27, 90.0)
        val bottomSpikeScoreSegment1Heading = robot.p.of(34.0233, 119.27, 180.0)
        val bottomSpikeScoreSegment2Start = robot.p.of(34.0233, 119.27, 180.0)
        val bottomSpikeScoreSegment2End = robot.p.of(34.0233, 119.27, 90.0)
        val bottomSpikeScoreSegment3Heading = robot.p.of(34.0233, 119.27, 90.0)

        val topFlowerOut = robot.p.of(46.6, 120.5, 90.0)
        val topFlowerIn = robot.p.of(46.6, 125.5, 90.0)
        val topFlower = robot.p.of(46.6, 125.5, 90.0)

        val bottomFlowerOut = robot.p.of(28.0, 47.0, 180.0)
        val bottomFlowerOutControl1 = robot.p.of(22.972, 80.6709, 0.0)
        val bottomFlowerOutSegment1Heading = robot.p.of(28.0, 47.0, 90.0)
        val bottomFlowerOutSegment2Start = robot.p.of(28.0, 47.0, 90.0)
        val bottomFlowerOutSegment2End = robot.p.of(28.0, 47.0, 180.0)
        val bottomFlowerOutSegment3Heading = robot.p.of(28.0, 47.0, 180.0)
        val bottomFlowerIn: Pose = robot.p.of(16.25, 47.0, 180.0)
        val bottomFlower = robot.p.of(15.25, 47.0, 180.0)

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

        fun topFlowerRepeatOut(): Path = Paths.line(topFlower, topFlowerOut).constant(topFlower)

        fun topFlowerRepeatIn(): Path = Paths.line(topFlowerOut, topFlowerIn).constant(topFlower)

        fun topFlowerRepeatOutTwo(): Path = Paths.line(topFlowerIn, topFlowerOut).constant(topFlower)

        fun topFlowerRepeatInTwo(): Path = Paths.line(topFlowerOut, topFlowerIn).constant(topFlower)

        fun bottomFlowerOut(): Path = Paths.curve(topFlower, bottomFlowerOutControl1, bottomFlowerOut).heading(Interpolator.piecewise().until(0.5, Interpolator.constant(bottomFlowerOutSegment1Heading)).until(0.98, Interpolator.linear(bottomFlowerOutSegment2Start, bottomFlowerOutSegment2End)).until(1.0, Interpolator.constant(bottomFlowerOutSegment3Heading)))

        fun bottomFlower(): Path = Paths.line(bottomFlowerOut, bottomFlower).constant(bottomFlower)

        fun bottomFlowerRepeatOut(): Path = Paths.line(bottomFlower, bottomFlowerOut).constant(bottomFlower)

        fun bottomFlowerRepeatIn(): Path = Paths.line(bottomFlowerOut, bottomFlowerIn).constant(bottomFlowerIn)

        fun bottomFlowerScore(): Path = Paths.line(bottomFlower, bottomFlowerScore).heading(Interpolator.piecewise().until(0.25, Interpolator.linear(bottomFlowerScoreSegment1Start, bottomFlowerScoreSegment1End)).until(1.0, Interpolator.constant(bottomFlowerScoreSegment2Heading)))

        fun loadingZone(): Path = Paths.curve(bottomFlowerScore, loadingZoneControl1, loadingZone).constant(loadingZone)

        return Groups.sequential(
            Commands.instant { intakeSS.intakeSpeed = robot.intakeDef; intakeSS.transferSpeed = robot.intakeFull; Constants.foresightConfig.maxPathSpeed.set(1.0) },
            Commands.waitMs(1200.0),
            firingSS.execFiring(),
            Commands.instant { Constants.foresightConfig.maxPathSpeed.set(0.4) },
            Commands.instant { intakeSS.intakeSpeed = robot.intakeDef; intakeSS.transferSpeed = robot.transferDef },
            PedroCommands.follow(robot.follower, bottomSpike())
                .with(bottomSpikeSpeed)
            ,
            Groups.parallel(
                Commands.instant { Constants.foresightConfig.maxPathSpeed.set(1.0) },
                PedroCommands.follow(robot.follower, bottomSpikeScore()),
                Groups.sequential(
                    Commands.waitMs(800.0),
                    Commands.instant { intakeSS.intakeSpeed = -robot.intakeDef; intakeSS.transferSpeed = robot.intakeFull }
                )
            ),
            firingSS.execFiring(),
            Groups.parallel(
                PedroCommands.follow(robot.follower, topFlowerOut()),
                flowerDSS.down()
            ),
            Commands.instant { intakeSS.intakeSpeed = robot.intakeDef; intakeSS.transferSpeed = robot.transferDef },
            PedroCommands.follow(robot.follower, topFlower()
                .with(Constants.foresightConfig.maxPathSpeed.at(0.7))),
            Commands.waitUntil { StateUtil.isTransferFull },
            //Groups.sequential(
            //    PedroCommands.follow(robot.follower, topFlowerRepeatOut()
            //        .with(Constants.foresightConfig.maxPathSpeed.at(0.4))
            //    ),
            //    PedroCommands.follow(robot.follower, topFlowerRepeatIn()
            //        .with(Constants.foresightConfig.maxPathSpeed.at(0.7))
            //    ),
            //    PedroCommands.follow(robot.follower, topFlowerRepeatOutTwo()
            //        .with(Constants.foresightConfig.maxPathSpeed.at(0.4))
            //    ),
            //    PedroCommands.follow(robot.follower, topFlowerRepeatInTwo()
            //        .with(Constants.foresightConfig.maxPathSpeed.at(0.7))
            //    ),
            //),
            Commands.instant { intakeSS.intakeSpeed = -robot.intakeDef; intakeSS.transferSpeed = robot.intakeFull },
            firingSS.execFiring(),
            Groups.parallel(
                flowerDSS.down(),
                PedroCommands.follow(robot.follower, bottomFlowerOut()),
            ),
            Commands.instant { intakeSS.intakeSpeed = robot.intakeDef; intakeSS.transferSpeed = robot.transferDef },
            PedroCommands.follow(robot.follower, bottomFlower()
                .with(Constants.foresightConfig.maxPathSpeed.at(0.7))
            ),
            Commands.waitMs(900.0),
            //Groups.sequential(
            //    PedroCommands.follow(robot.follower, bottomFlowerRepeatOut()
            //        .with(Constants.foresightConfig.maxPathSpeed.at(0.4))
            //    ),
            //    PedroCommands.follow(robot.follower, bottomFlowerRepeatIn()
            //        .with(Constants.foresightConfig.maxPathSpeed.at(0.6))
            //    ),
            //),
            Groups.parallel(
                PedroCommands.follow(robot.follower, bottomFlowerScore()),
                Groups.sequential(
                    Commands.waitMs(750.0),
                    flowerDSS.back(),
                    Commands.instant { intakeSS.intakeSpeed = -robot.intakeDef; intakeSS.transferSpeed = robot.intakeFull }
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