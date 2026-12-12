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
        bottomCellStartWall = robot.p.of(31.0, 9.0, 90.0)
        robot.follower.setPose(bottomCellStartWall)
    }

    override fun onStart() {
        Scheduler.schedule(runAuto())
    }

    override fun onLoop() {
    }

    fun runAuto(): Command {
        val bottomCellPullOut = robot.p.of(31.0, 14.0, 90.0)

        val bottomSpikeOut = robot.p.of(9.0, 20.0, 270.0)
        val bottomSpikeOutSegment1Start = robot.p.of(9.0, 20.0, 45.0)
        val bottomSpikeOutSegment1End = robot.p.of(9.0, 20.0, 270.0)
        val bottomSpikeOutSegment2Heading = robot.p.of(9.0, 20.0, 270.0)
        val bottomSpike = if (alliance == Robot.Alliance.RED) {
            robot.p.of(8.7, 10.6, 270.0)
        } else {
            robot.p.of(8.7 - 1.5, 10.6 + 0.1, 270.0)
        }
        val bottomSpikeStrafeOut = robot.p.of(15.0, 10.5, 270.0)
        val bottomSpikeScore = robot.p.of(34.0233, 119.27, 270.0)

        val topFlowerOut = robot.p.of(46.4, 120.0, 90.0)
        val topFlower = robot.p.of(46.4, 127.1, 90.0)
        val topFlowerIn = robot.p.of(46.4, 125.5, 90.0)

        val topFlowerScore = robot.p.of(46.6, 121.25, -80.0)
        val topFlowerScoreSegment1Start = robot.p.of(46.6, 121.0, 90.0)
        val topFlowerScoreSegment1End = robot.p.of(46.6, 121.0, -80.0)
        val topFlowerScoreSegment2Heading = robot.p.of(46.6, 121.0, -80.0)

        val bottomFlowerOut = robot.p.of(28.0, 46.0, 180.0)
        val bottomFlowerOutControl1 = robot.p.of(22.972, 80.6709, 0.0)
        val bottomFlowerIn: Pose = robot.p.of(16.2, 46.0, 180.0)
        val bottomFlower = robot.p.of(13.0, 46.0, 180.0)

        val bottomFlowerScore = robot.p.of(37.6167, 122.6025, -90.0)
        val bottomFlowerScoreSegment1Start = robot.p.of(37.6167, 122.6025, 180.0)
        val bottomFlowerScoreSegment1End = robot.p.of(37.6167, 122.6025, 270.0)
        val bottomFlowerScoreSegment2Heading = robot.p.of(37.6167, 122.6025, 270.0)

        val loadingZone = robot.p.of(13.6883, 89.4902, 0.0)

        fun bottomCellPullOut(): Path = Paths.line(bottomCellStartWall, bottomCellPullOut).constant(bottomCellPullOut)

        fun bottomSpikeOut(): Path = Paths.line(bottomCellPullOut, bottomSpikeOut).heading(Interpolator.piecewise().until(0.8969, Interpolator.linear(robot.follower.pose(), bottomSpikeOutSegment1End)).until(1.0, Interpolator.constant(bottomSpikeOutSegment2Heading)))

        fun bottomSpike(): Path = Paths.line(bottomSpikeOut, bottomSpike).constant(bottomSpike)

        fun bottomSpikeRepeatOut(): Path = Paths.line(bottomSpike, bottomSpikeStrafeOut).constant(bottomSpike)

        fun bottomSpikeRepeatIn(): Path = Paths.line(bottomSpikeStrafeOut, bottomSpike).constant(bottomSpike)

        fun bottomSpikeScore(): Path = Paths.line(bottomSpike, bottomSpikeScore).constant(bottomSpikeScore)

        fun topFlowerOut(): Path = Paths.line(bottomSpikeScore, topFlowerOut).constant(topFlowerOut)

        fun topFlower(): Path = Paths.line(topFlowerOut, topFlower).constant(topFlower)

        fun topFlowerRepeatOut(): Path = Paths.line(topFlower, topFlowerOut).constant(topFlower)

        fun topFlowerRepeatIn(): Path = Paths.line(topFlowerOut, topFlowerIn).constant(topFlower)

        fun topFlowerRepeatOutTwo(): Path = Paths.line(topFlowerIn, topFlowerOut).constant(topFlower)

        fun topFlowerRepeatInTwo(): Path = Paths.line(topFlowerOut, topFlowerIn).constant(topFlower)

        fun topFlowerScore(): Path = Paths.line(topFlowerIn, topFlowerScore).heading(Interpolator.piecewise().until(0.9, Interpolator.linear(topFlowerScoreSegment1Start, topFlowerScoreSegment1End)).until(1.0, Interpolator.constant(topFlowerScoreSegment2Heading)))

        fun bottomFlowerOut(): Path = Paths.curve(topFlowerScore, bottomFlowerOutControl1, bottomFlowerOut).constant(bottomFlowerOut)

        fun bottomFlower(): Path = Paths.line(bottomFlowerOut, bottomFlower).constant(bottomFlower)

        fun bottomFlowerRepeatOut(): Path = Paths.line(bottomFlower, bottomFlowerOut).constant(bottomFlower)

        fun bottomFlowerRepeatIn(): Path = Paths.line(bottomFlowerOut, bottomFlowerIn).constant(bottomFlowerIn)

        fun bottomFlowerScore(): Path = Paths.line(bottomFlower, bottomFlowerScore).heading(Interpolator.piecewise().until(0.25, Interpolator.linear(bottomFlowerScoreSegment1Start, bottomFlowerScoreSegment1End)).until(1.0, Interpolator.constant(bottomFlowerScoreSegment2Heading)))

        fun loadingZone(): Path = Paths.line(bottomFlowerScore, loadingZone).constant(loadingZone)

        return Groups.sequential(
            Commands.instant { intakeSS.intakeSpeed = robot.intakeFull; intakeSS.transferSpeed = robot.intakeFull; Constants.foresightConfig.maxPathSpeed.at(1.0) },
            PedroCommands.follow(robot.follower, bottomCellPullOut()),
            Commands.waitMs(75.0),
            firingSS.execFiring(),
            PedroCommands.follow(robot.follower, bottomSpikeOut()),
            PedroCommands.follow(robot.follower, bottomSpike()
                .with(Constants.foresightConfig.maxPathSpeed.at(0.4))
                .with(Constants.foresightConfig.timeoutConstraint.at(3.0))),
            Groups.sequential(
                PedroCommands.follow(robot.follower, bottomSpikeRepeatOut()
                    .with(Constants.foresightConfig.maxPathSpeed.at(0.4))
                ),
                PedroCommands.follow(robot.follower, bottomSpikeRepeatIn()
                    .with(Constants.foresightConfig.maxPathSpeed.at(0.5))
                ),
            ),
            Groups.parallel(
                PedroCommands.follow(robot.follower, bottomSpikeScore()),
                Groups.sequential(
                    Commands.waitMs(400.0),
                    Commands.instant { intakeSS.intakeSpeed = robot.intakeFull; intakeSS.transferSpeed = robot.intakeFull }
                )
            ),
            firingSS.execFiring(),
            Groups.parallel(
                PedroCommands.follow(robot.follower, topFlowerOut()),
                flowerDSS.down()
            ),
            PedroCommands.follow(robot.follower, topFlower()
                .with(Constants.foresightConfig.maxPathSpeed.at(0.7))),
            Commands.waitMs(1200.0),
            Groups.sequential(
                PedroCommands.follow(robot.follower, topFlowerRepeatOut()
                    .with(Constants.foresightConfig.maxPathSpeed.at(0.4))
                ),
                PedroCommands.follow(robot.follower, topFlowerRepeatIn()
                    .with(Constants.foresightConfig.maxPathSpeed.at(0.7))
                ),
                PedroCommands.follow(robot.follower, topFlowerRepeatOutTwo()
                    .with(Constants.foresightConfig.maxPathSpeed.at(0.4))
                ),
                PedroCommands.follow(robot.follower, topFlowerRepeatInTwo()
                    .with(Constants.foresightConfig.maxPathSpeed.at(0.7))
                ),
            ),
            Commands.instant { intakeSS.intakeSpeed = robot.intakeFull; intakeSS.transferSpeed = robot.intakeFull },
            PedroCommands.follow(robot.follower, topFlowerScore()),
            Groups.parallel(
                firingSS.execFiring(),
                Groups.sequential(
                    Commands.waitMs(75.0),
                    flowerDSS.back(),
                )
            ),
            Groups.parallel(
                flowerDSS.down(),
                PedroCommands.follow(robot.follower, bottomFlowerOut()),
            ),
            PedroCommands.follow(robot.follower, bottomFlower()
                .with(Constants.foresightConfig.maxPathSpeed.at(0.7))
            ),
            Commands.waitMs(900.0),
            Groups.sequential(
                PedroCommands.follow(robot.follower, bottomFlowerRepeatOut()
                    .with(Constants.foresightConfig.maxPathSpeed.at(0.4))
                ),
                PedroCommands.follow(robot.follower, bottomFlowerRepeatIn()
                    .with(Constants.foresightConfig.maxPathSpeed.at(0.6))
                ),
            ),
            Groups.parallel(
                PedroCommands.follow(robot.follower, bottomFlowerScore()),
                Groups.sequential(
                    Commands.waitMs(750.0),
                    flowerDSS.back(),
                    Commands.instant { intakeSS.intakeSpeed = robot.intakeFull; intakeSS.transferSpeed = robot.intakeFull }
                ),
            ),
            Commands.waitMs(75.0),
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