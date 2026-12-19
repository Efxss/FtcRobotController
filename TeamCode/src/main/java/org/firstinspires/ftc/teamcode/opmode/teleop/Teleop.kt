package org.firstinspires.ftc.teamcode.opmode.teleop

import com.bylazar.configurables.annotations.Configurable
import com.bylazar.configurables.annotations.Sorter
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import org.firstinspires.ftc.teamcode.config.Robot
import org.firstinspires.ftc.teamcode.config.customOpMode.TeleOpMode

@Configurable
@TeleOp
class Teleop : TeleOpMode() {
    companion object {
        @JvmField
        @Sorter(sort = 0)
        var fkp: Double = 10.0
        @JvmField
        @Sorter(sort = 1)
        var fki: Double = 0.0
        @JvmField
        @Sorter(sort = 2)
        var fkd: Double = 0.0
        @JvmField
        @Sorter(sort = 3)
        var fks: Double = 100.0
        @JvmField
        @Sorter(sort = 4)
        var fkv: Double = 1.4
        @JvmField
        @Sorter(sort = 5)
        var fVoltRef: Double = 12.5
        @JvmField
        @Sorter(sort = 6)
        var fUseVoltComp: Boolean = true
        @JvmField
        @Sorter(sort = 7)
        var fSpeedTolerance: Double = 40.0
        @JvmField
        @Sorter(sort = 8)
        var privateHoodAngle: Double = 0.1
        @JvmField
        @Sorter(sort = 9)
        var privateWheelPower: Double = 0.56
        @JvmField
        @Sorter(sort = 10)
        var fVolleyBoost: Double = 0.08
        @JvmField
        @Sorter(sort = 11)
        var fShotDropThreshold: Double = 120.0
        @JvmField
        @Sorter(sort = 12)
        var fInitRampVel = 0.28
        @JvmField
        @Sorter(sort = 13)
        var fLastRampVel = 0.5

    }
    override val alliance = Robot.Alliance.RED
    //override val alliance = StateUtil.alliance

    override fun onInit() {
    }

    override fun onStart() {
        firingSS.calcFiring(false).schedule()
    }

    override fun onLoop() {
        //robot.follower.manual(dp)
        firingSS.apply {
            power = privateWheelPower; hoodAngle = privateHoodAngle
            kP = fkp; kI = fki; kD = fkd
            kS = fks; kV = fkv
            voltRef = fVoltRef
            useVoltComp = fUseVoltComp
            speedTolerance = fSpeedTolerance
            volleyBoost = fVolleyBoost
            shotDropThreshold = fShotDropThreshold
        }
        robot.follower.update()
        elapsedTime.reset()
    }
}