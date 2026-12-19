package org.firstinspires.ftc.teamcode.config.customOpMode

import com.pedropathing.drivetrain.DrivePowers
import com.pedropathing.follower.ManualDrive
import com.pedropathing.ivy.Scheduler
import com.pedropathing.math.Pose
import com.qualcomm.robotcore.eventloop.opmode.OpMode
import com.qualcomm.robotcore.util.ElapsedTime
import com.seattlesolvers.solverslib.util.Timing
import org.firstinspires.ftc.teamcode.config.Robot
import org.firstinspires.ftc.teamcode.config.subSystem.FiringSS
import org.firstinspires.ftc.teamcode.config.subSystem.FlowerDSS
import org.firstinspires.ftc.teamcode.config.subSystem.HubSS
import org.firstinspires.ftc.teamcode.config.subSystem.IntakeSS
import org.firstinspires.ftc.teamcode.config.util.DebugUtil
import org.firstinspires.ftc.teamcode.config.util.DrawingUtil
import org.firstinspires.ftc.teamcode.config.util.StateUtil

/**
 * Custom-made OpMode for making a TeleOP that has needed code for a OpMode
 * @author Jonny Todd - 29403 PiBytes
 */
abstract class TeleOpMode : OpMode() {

    // Shared resources
    protected lateinit var robot: Robot
    protected lateinit var hubSS: HubSS
    protected lateinit var debugUtil: DebugUtil
    protected lateinit var intakeSS: IntakeSS
    protected lateinit var firingSS: FiringSS
    protected lateinit var flowerDSS: FlowerDSS
    protected var resetPose = Pose(9.0, 8.8, Math.toRadians(90.0))
    protected var dp: DrivePowers = ManualDrive.fieldCentric(0.0, 0.0, 0.0, 0.0)
    private var flowerDB = 0
    private val firstFullTimer: Timing.Timer = Timing.Timer(1500, java.util.concurrent.TimeUnit.MILLISECONDS)
    private val intakeRate: Timing.Rate = Timing().Rate(25)
    private var firstFullBool: Boolean = true
    lateinit var elapsedTime: ElapsedTime


    // Custom lifecycle hooks

    /**
     * Mandatory property that defines which alliance this teleop runs for.
     * Must be overridden by the subclass (e.g. `override val alliance = Alliance.BLUE`)
     */
    abstract val alliance: Robot.Alliance

    /**
     * Mandatory function that will run all code inside one time upon pressing the initialization button
     */
    abstract fun onInit()
    /**
     * Mandatory function that will run all code inside continuously upon pressing the start button
     */
    abstract fun onLoop()

    /**
     * Optional function that will run all code inside continuously upon pressing the initialization button until start button is pressed
     */
    open fun onInitLoop() {}

    /**
     * Optional function that will run all code inside one time upon pressing the start button
     */
    open fun onStart() {}
    /**
     * Optional function that will run all code inside one time upon pressing the stop button
     */
    open fun onStop() {}

    final override fun init() {
        // Any other shared init (hardware caching, subsystems, etc.)
        robot = Robot(hardwareMap)
        elapsedTime = ElapsedTime()

        // declare Panels and init the debug util
        robot.initPanels()
        debugUtil = DebugUtil(robot.panels)
        debugUtil.showInit()
        // Reset Ivy scheduler so commands from a previous OpMode don't carry over
        Scheduler.reset()

        // Init all utils and SS
        robot.initPedro()
        debugUtil.update(telemetry)
        intakeSS = IntakeSS(robot)
        firingSS = FiringSS(robot,alliance,intakeSS)
        flowerDSS = FlowerDSS(robot)
        hubSS = HubSS(hardwareMap)
        firingSS.reset()
        elapsedTime.reset()
        onInit()
    }

    final override fun init_loop() {
        // Clear the bulk read cache
        hubSS.clearCache()
        // Draw on Panels
        onInitLoop()
    }

    final override fun start() {
        resetRuntime()
        resetPose = when (alliance) {
            Robot.Alliance.BLUE -> { Pose(9.0, 9.0, Math.toRadians(90.0)) } // Corner
            //Robot.Alliance.RED -> { Pose(132.3, 132.4, Math.toRadians(90.0)) }
            //Robot.Alliance.BLUE -> { Pose(55.5, 9.0, Math.toRadians(90.0)) } // Corner close alliance
            //Robot.Alliance.RED -> { Pose(132.3, 132.3, Math.toRadians(270.0)) } // Corner close alliance
            Robot.Alliance.RED -> { Pose(55.0, 9.0, Math.toRadians(90.0)) } // Corner close alliance
        }
        //Scheduler.schedule(intakeSS.runIntake())
        Scheduler.schedule(firingSS.calcHalf())
        robot.genTab()
        onStart()
    }

    final override fun loop() {
        // Clear the bulk read cache
        hubSS.clearCache()

        // Run the Ivy Scheduler to actually update Commands
        Scheduler.execute()

        //Show and update debug
        debugUtil.showAllDebugTeleop(robot.follower,alliance,runtime,gamepad1,firingSS.getHalf(),firingSS,intakeSS,flowerDB,elapsedTime.milliseconds(),robot)
        debugUtil.update(telemetry)

        // Draw on Panels
        DrawingUtil.drawPose(robot.follower)

        when (alliance) {
            Robot.Alliance.BLUE -> {
                dp = if (gamepad1.right_trigger >= 0.1) {
                    ManualDrive.fieldCentric(
                        gamepad1.left_stick_y.toDouble() * 0.35,
                        gamepad1.left_stick_x.toDouble() * 0.35,
                        -gamepad1.right_stick_x.toDouble() * 0.35,
                        robot.follower.pose().heading()
                    )
                } else {
                    ManualDrive.fieldCentric(
                        gamepad1.left_stick_y.toDouble(),
                        gamepad1.left_stick_x.toDouble(),
                        -gamepad1.right_stick_x.toDouble(),
                        robot.follower.pose().heading()
                    )
                }
            }
            Robot.Alliance.RED -> {
                // TODO NEEDS TO BE - ON ALL STICKS THIS IS TEMP FOR TESTING
                dp = if (gamepad1.right_trigger >= 0.1) {
                    ManualDrive.fieldCentric(
                        gamepad1.left_stick_y.toDouble() * 0.35,
                        gamepad1.left_stick_x.toDouble() * 0.35,
                        -gamepad1.right_stick_x.toDouble() * 0.35,
                        robot.follower.pose().heading()
                    )
                } else {
                    ManualDrive.fieldCentric(
                        gamepad1.left_stick_y.toDouble(),
                        gamepad1.left_stick_x.toDouble(),
                        -gamepad1.right_stick_x.toDouble(),
                        robot.follower.pose().heading()
                    )
                }
            }
            //Robot.Alliance.RED -> {
            //    dp = ManualDrive.fieldCentric(
            //        -gamepad1.left_stick_y.toDouble(),
            //        -gamepad1.left_stick_x.toDouble(),
            //        -gamepad1.right_stick_x.toDouble(),
            //        robot.follower.pose().heading()
            //    )
            //}
        }

        if (gamepad1.leftBumperWasPressed()) { intakeSS.reverseIntake(true) }
        if (gamepad1.leftBumperWasReleased()) { intakeSS.reverseIntake(false) }
        if (gamepad1.rightBumperWasPressed()) { firingSS.execFiring().schedule() }
        if (gamepad1.crossWasPressed()) { robot.follower.setPose(resetPose) }
        if (gamepad1.circleWasPressed()) { StateUtil.isTransferFullOver = true }
        if (gamepad1.triangleWasReleased()) {
            when (flowerDB) {
                0 -> { flowerDSS.down().schedule(); flowerDB = 1 }
                1 -> { flowerDSS.back().schedule(); flowerDB = 0 }
            }
        }
        if (StateUtil.isTransferFull) {
            if (firstFullBool) { firstFullTimer.start();firstFullBool = false;return }
            if (!firstFullTimer.done()) return
            if (!StateUtil.isFiring) {
                if (intakeRate.atTime()) {
                    intakeSS.intakeSpeed = -robot.intakeDef
                    intakeSS.transferSpeed = robot.intakeFull
                }
            }
            robot.led.green()
        } else if (!StateUtil.isFiring) {
            intakeSS.intakeSpeed = robot.intakeDef
            robot.led.blue()
        }
        onLoop()
    }

    final override fun stop() {
        intakeSS.runIntake().cancel()
        listOf(firingSS.calcFiring(), /*firingSS.calcHalf(),*/ firingSS.execFiring()).forEach { it.cancel() }
        onStop()
    }

    // Custom functions
}