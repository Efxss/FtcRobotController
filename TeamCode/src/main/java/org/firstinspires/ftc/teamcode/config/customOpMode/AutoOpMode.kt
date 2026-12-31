package org.firstinspires.ftc.teamcode.config.customOpMode

import com.pedropathing.follower.Follower
import com.pedropathing.ivy.Command
import com.pedropathing.ivy.Scheduler
import com.pedropathing.ivy.commands.Commands
import com.pedropathing.ivy.pedro.PedroCommands
import com.pedropathing.paths.Path
import com.qualcomm.robotcore.eventloop.opmode.OpMode
import com.qualcomm.robotcore.util.ElapsedTime
import org.firstinspires.ftc.teamcode.config.Robot
import org.firstinspires.ftc.teamcode.config.subSystem.FiringSS
import org.firstinspires.ftc.teamcode.config.subSystem.FlowerDSS
import org.firstinspires.ftc.teamcode.config.subSystem.HubSS
import org.firstinspires.ftc.teamcode.config.subSystem.IntakeSS
import org.firstinspires.ftc.teamcode.config.util.DebugUtil
import org.firstinspires.ftc.teamcode.config.util.DrawingUtil
import org.firstinspires.ftc.teamcode.config.util.StateUtil
import kotlin.math.abs

/**
 * Custom-made OpMode for making an Auto that has needed code for a OpMode
 * @author Jonny Todd - 29403 PiBytes
 */
abstract class AutoOpMode : OpMode() {

    // Shared resources
    protected lateinit var robot: Robot
    protected lateinit var hubSS: HubSS
    protected lateinit var debugUtil: DebugUtil
    protected lateinit var intakeSS: IntakeSS
    protected lateinit var firingSS: FiringSS
    protected lateinit var flowerDSS: FlowerDSS

    // Custom lifecycle hooks

    /**
     * Mandatory property that defines which alliance this auto runs for.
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
        // Any other shared init (hardware caching, subsystems, etc...)
        robot = Robot(hardwareMap)

        // declare Panels and init the debug util
        robot.initPanels()
        robot.initPedro()
        debugUtil = DebugUtil(robot.panels)
        debugUtil.showInit()

        // Reset Ivy scheduler so commands from a previous OpMode don't carry over
        Scheduler.reset()

        // Init bulkRead
        debugUtil.update(telemetry)
        intakeSS = IntakeSS(robot)
        firingSS = FiringSS(robot,alliance,intakeSS)
        flowerDSS = FlowerDSS(robot)
        hubSS = HubSS(hardwareMap)
        firingSS.reset()
        onInit()
    }

    final override fun init_loop() {
        // Clear the bulk read cache
        hubSS.clearCache()
        onInitLoop()
    }

    final override fun start() {
        resetRuntime()
        Scheduler.schedule(intakeSS.runIntake())
        Scheduler.schedule(firingSS.calcFiring(true))
        Scheduler.schedule(firingSS.calcHalf())
        robot.genTab()
        onStart()
    }

    final override fun loop() {
        // Clear the bulk read cache
        hubSS.clearCache()

        // Run the Ivy Scheduler to actually update Commands
        Scheduler.execute()

        // Draw on Panels
        DrawingUtil.drawPose(robot.follower)

        // Update PedroPathing
        robot.follower.update()

        //Show and update debug
        debugUtil.showAllDebugAuto(robot.follower, alliance, runtime, robot)
        debugUtil.update(telemetry)
        onLoop()
    }

    final override fun stop() {
        StateUtil.endOfAutoPose = robot.follower.pose()
        StateUtil.alliance = alliance
        intakeSS.runIntake().cancel()
        listOf(firingSS.calcFiring(), firingSS.execFiring()).forEach { it.cancel() }
        onStop()
    }

    // Custom functions

    // Is Stuck Code
    private val isStuckTimer = ElapsedTime()

    val isStuck: Boolean
        get() = robot.follower.following() && isStuckTimer.milliseconds() >= 500.0

    fun isStuckUpdate(): Command = Commands.infinite {
        val velocity = robot.follower.velocity()
        // First Number for linSpeed is the min in/s and the last number is the min rad/s
        val moving = velocity.linSpeed() > 10.0 || abs(velocity.omega) > 0.2
        if (!robot.follower.following() || moving) isStuckTimer.reset()
    }
    fun followToStuck(follower: Follower, path: Path): Command = PedroCommands.follow(follower, path)
        .setDone { follower.atParametricEnd() || this.isStuck }
        .setEnd { if (this.isStuck) follower.stop() }
}
