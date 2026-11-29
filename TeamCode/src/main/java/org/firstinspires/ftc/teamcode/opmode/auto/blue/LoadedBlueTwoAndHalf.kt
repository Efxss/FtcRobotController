package org.firstinspires.ftc.teamcode.opmode.auto.blue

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
import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import org.firstinspires.ftc.teamcode.config.Robot
import org.firstinspires.ftc.teamcode.config.customOpMode.AutoOpMode
import org.firstinspires.ftc.teamcode.config.pedroPathing.Constants

@Autonomous(group = "Blue Auto", name = "Bottom Cell Two Half Tip Park Blue"/*, preselectTeleOp = "Teleop"*/)
class LoadedBlueTwoAndHalf : AutoOpMode() {
    override val alliance = Robot.Alliance.BLUE
    lateinit var bottomCellStartWall: Pose
    override fun onInit() {
        robot.p = PoseFactory.degrees().mirrorX(71.0).mirrorY(70.75)
        bottomCellStartWall = robot.p.of(31.0, 8.0, 90.0)
        robot.follower.setPose(bottomCellStartWall)
    }

    override fun onStart() {
        Scheduler.schedule(runAuto())
    }

    override fun onLoop() {
    }

    fun runAuto(): Command {
        val bottomCellPullOut: Pose = robot.p.of(31.0, 21.0, 90.0)

        val bottomFlowerOut: Pose = robot.p.of(28.0, 46.0, 180.0)
        val bottomFlower: Pose = robot.p.of(13.2, 46.0, 180.0)
        val bottomFlowerIn: Pose = robot.p.of(16.2, 46.0, 180.0)
        val bottomFlowerScore: Pose = robot.p.of(34.0233, 118.2689, -55.0)

        val bottomFlowerScoreControl1: Pose = robot.p.of(33.5291, 41.6524, 0.0)
        val bottomFlowerScoreSegment1Start: Pose = robot.p.of(34.0233, 120.2689, 180.0)
        val bottomFlowerScoreSegment1End: Pose = robot.p.of(34.0233, 120.2689, 90.0)
        val bottomFlowerScoreSegment2Heading: Pose = robot.p.of(34.0233, 120.2689, 90.0)
        val bottomFlowerScoreSegment3Heading: Pose = robot.p.of(34.0233, 120.2689, -55.0)

        val topFlower: Pose = robot.p.of(46.3, 125.0, 90.0)
        val topFlowerControl1: Pose = robot.p.of(48.1672, 97.4875, 0.0)
        val topFlowerOut: Pose = robot.p.of(46.6, 114.0, 90.0)
        val topFlowerScore: Pose = robot.p.of(46.6, 119.0, -80.0)

        val topFlowerScoreSegment1Start: Pose = robot.p.of(46.6, 117.0, 90.0)
        val topFlowerScoreSegment1End: Pose = robot.p.of(46.6, 117.0, -80.0)
        val topFlowerScoreSegment2Heading: Pose = robot.p.of(46.6, 117.0, -80.0)

        val bottomSpikeOut = robot.p.of(9.5, 26.0, 270.0)
        val bottomSpikeOutControl1 = robot.p.of(21.9914, 115.8159, 0.0)
        val bottomSpikeOutControl2 = robot.p.of(7.7599, 42.5758, 0.0)
        val bottomSpikeOutControl3 = robot.p.of(38.4145, 80.1943, 0.0)
        val bottomSpike = robot.p.of(8.0, 11.0, 270.0)
        val bottomSpikeStrafeOut = robot.p.of(15.0, 11.0, 270.0)

        fun bottomCellPullOut(): Path {
            return Paths.line(
                bottomCellStartWall,
                bottomCellPullOut
            ).constant(
                bottomCellPullOut
            )
        }

        fun bottomFlowerOut(): Path {
            return Paths.line(
                bottomCellPullOut,
                bottomFlowerOut
            )
                .constant(
                    bottomFlowerOut
                )
        }

        fun bottomFlower(): Path {
            return Paths.line(
                bottomFlowerOut,
                bottomFlower
            ).constant(
                bottomFlower
            )
        }

        fun bottomFlowerRepeatOut(): Path {
            return Paths.line(
                bottomFlower,
                bottomFlowerOut
            ).constant(
                bottomFlower
            )
        }

        fun bottomFlowerRepeatIn(): Path {
            return Paths.line(
                bottomFlowerOut,
                bottomFlowerIn
            ).constant(
                bottomFlowerIn
            )
        }

        fun bottomFlowerScore(): Path {
            return Paths.curve(
                bottomFlowerIn,
                bottomFlowerScoreControl1,
                bottomFlowerScore
            ).heading(
                Interpolator.piecewise()
                    .until(
                        0.25,
                        Interpolator.linear(
                            bottomFlowerScoreSegment1Start,
                            bottomFlowerScoreSegment1End
                        )
                    )
                    .until(
                        0.99,
                        Interpolator.constant(bottomFlowerScoreSegment2Heading)
                    )
                    .until(
                        1.0,
                        Interpolator.constant(bottomFlowerScoreSegment3Heading)
                    )
            )
        }

        fun topFlower(): Path {
            return Paths.curve(
                bottomFlowerScore,
                topFlowerControl1,
                topFlower
            ).constant(
                topFlower
            )
        }

        fun topFlowerRepeatOut(): Path {
            return Paths.line(
                topFlower,
                topFlowerOut
            ).constant(
                topFlower
            )
        }

        fun topFlowerRepeatIn(): Path {
            return Paths.line(
                topFlowerOut,
                topFlower
            ).constant(
                topFlower
            )
        }

        fun topFlowerScore(): Path {
            return Paths.line(
                topFlowerOut,
                topFlowerScore
            ).heading(
                Interpolator.piecewise()
                    .until(
                        0.9,
                        Interpolator.linear(
                            topFlowerScoreSegment1Start,
                            topFlowerScoreSegment1End
                        )
                    )
                    .until(
                        1.0,
                        Interpolator.constant(topFlowerScoreSegment2Heading)
                    )
            )
        }

        fun bottomSpikeOut(): Path {
            return Paths.curve(
                topFlowerScore,
                bottomSpikeOutControl1,
                bottomSpikeOutControl2,
                bottomSpikeOutControl3,
                bottomSpikeOut
            )
                .constant(
                    bottomSpikeOut
                )
        }

        fun bottomSpike(): Path {
            return Paths.line(
                bottomSpikeOut,
                bottomSpike
            )
                .constant(
                    bottomSpike
                )
        }

        fun bottomSpikeRepeatOut(): Path {
            return Paths.line(
                bottomSpike,
                bottomSpikeStrafeOut
            )
                .constant(
                    bottomSpike
                )
        }

        fun bottomSpikeRepeatIn(): Path {
            return Paths.line(
                bottomSpikeStrafeOut,
                bottomSpike
            )
                .constant(
                    bottomSpike
                )
        }

        return Groups.sequential(
            //Groups.deadline(
            //    //Commands.instant { firingSS.hoodAngle = 0.05; firingSS.power = 0.75 },
            //),
            PedroCommands.follow(robot.follower, bottomCellPullOut()),
            Commands.waitMs(75.0),
            firingSS.execFiring(true),
            Groups.parallel(
                PedroCommands.follow(robot.follower, bottomFlowerOut()),
                flowerDSS.down()
            ),
            PedroCommands.follow(robot.follower, bottomFlower()
                .with(Constants.foresightConfig.maxPathSpeed.at(0.65))
            ),
            Commands.waitMs(700.0),
            Groups.sequential(
                PedroCommands.follow(robot.follower, bottomFlowerRepeatOut()
                    .with(Constants.foresightConfig.maxPathSpeed.at(0.4))
                ),
                PedroCommands.follow(robot.follower, bottomFlowerRepeatIn()
                    .with(Constants.foresightConfig.maxPathSpeed.at(0.5))
                ),
            ),
            Commands.waitMs(200.0),
            Groups.parallel(
                PedroCommands.follow(robot.follower, bottomFlowerScore()),
                Groups.sequential(
                    Commands.waitMs(1000.0),
                    Commands.instant { intakeSS.speed = 0.1 },
                    flowerDSS.back()
                ),
            ),
            //Commands.instant { firingSS.hoodAngle = 0.14; firingSS.power = 0.8 },
            Commands.waitMs(800.0),
            firingSS.execFiring(true),
            Groups.parallel(
                PedroCommands.follow(robot.follower, topFlower()
                    .with(Constants.foresightConfig.maxPathSpeed.at(0.7))),
                flowerDSS.down()
            ),
            Commands.waitMs(700.0),
            Groups.sequential(
                PedroCommands.follow(robot.follower, topFlowerRepeatOut()
                    .with(Constants.foresightConfig.maxPathSpeed.at(0.4))
                ),
                PedroCommands.follow(robot.follower, topFlowerRepeatIn()
                    .with(Constants.foresightConfig.maxPathSpeed.at(0.5))
                ),
            ),
            Commands.waitMs(200.0),
            PedroCommands.follow(robot.follower, topFlowerScore()),
            //Commands.instant { firingSS.hoodAngle = 0.02; firingSS.power = 0.7 },
            Commands.waitMs(500.0),
            Groups.parallel(
                flowerDSS.back(),
                firingSS.execFiring(true),
            ),
            PedroCommands.follow(robot.follower, bottomSpikeOut()),
            Commands.waitMs(50.0),
            PedroCommands.follow(robot.follower, bottomSpike()
                .with(Constants.foresightConfig.maxPathSpeed.at(0.3))),
            Groups.sequential(
                PedroCommands.follow(robot.follower, bottomSpikeRepeatOut()
                    .with(Constants.foresightConfig.maxPathSpeed.at(0.4))
                ),
                PedroCommands.follow(robot.follower, bottomSpikeRepeatIn()
                    .with(Constants.foresightConfig.maxPathSpeed.at(0.5))
                ),
            ),
        )
    }
}
