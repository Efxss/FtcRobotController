package org.firstinspires.ftc.teamcode.config.subSystem

import com.bylazar.telemetry.TelemetryManager
import com.pedropathing.ivy.Command
import com.pedropathing.ivy.commands.Commands
import com.pedropathing.ivy.groups.Groups
import com.qualcomm.robotcore.util.ElapsedTime
import org.firstinspires.ftc.teamcode.config.Robot
import org.firstinspires.ftc.teamcode.config.util.FlywheelFit
import org.firstinspires.ftc.teamcode.config.util.FlywheelGains
import org.firstinspires.ftc.teamcode.config.util.FlywheelPIDSV
import org.firstinspires.ftc.teamcode.config.util.PIDSV
import java.util.Locale
import kotlin.math.abs

/**
 * Finds the flywheel gains by itself:
 * 1. SWEEP holds a few powers to get kS and kV, and how fast the wheel reacts
 * 2. REFINE fakes a shot by letting the wheel slow down then keeps the P, I, D that recover best
 */
class FlywheelTunerSS(
    private val robot: Robot,
    private val targetPower: Double,
) {
    enum class Stage { WAITING, SWEEP, REFINE, DONE, TESTING, STOPPED, FAILED }

    private val sweepPowers = listOf(0.3, 0.4, 0.5, 0.6, 0.7, 0.8)
    private val steadyWindow = 1.0
    private val steadyTolerance = 8.0
    private val dipAmount = 0.08
    private val recoverTime = 1.2

    private val tweaks: List<(PIDSV) -> PIDSV> = listOf(
        { it },
        { it.copy(kP = it.kP * 1.4) },
        { it.copy(kP = it.kP * 0.7) },
        { it.copy(kI = it.kI * 2.0) },
        { it.copy(kI = it.kI * 0.5) },
        { it.copy(kD = it.kP * response.delay * 0.5) },
    )

    private val controller = FlywheelPIDSV()
    private val clock = ElapsedTime()
    private val stepTimer = ElapsedTime()
    private val samples = mutableListOf<FlywheelFit.Sample>()
    private val points = mutableListOf<FlywheelFit.Point>()
    private var response = FlywheelFit.Response(1.0, 0.05)
    private var routine: Command? = null

    private var volts = robot.getVolts()
    private var velocity = 0.0
    private var target = 0.0
    private var power = 0.0
    private var lastTime = 0.0
    private var cost = 0.0
    private var bestCost = Double.MAX_VALUE
    private var best = FlywheelGains.get()
    private var candidate = best
    private var tweakNumber = 0
    private var message = ""

    var stage = Stage.WAITING
        private set

    fun tune(): Command {
        val steps = mutableListOf<Command>(Commands.instant { begin() })
        sweepPowers.forEach { steps.add(sweepStep(it)) }
        steps.add(Commands.instant { fitSweep() })
        tweaks.forEach { tweak ->
            steps.add(Commands.instant { candidate = tweak(best); cost = 0.0; tweakNumber++ })
            repeat(2) { steps.addAll(listOf(settle(), fakeShot(), recover())) }
            steps.add(Commands.instant { judge() })
        }
        steps.add(Commands.instant { finish() })
        return Groups.sequential(*steps.toTypedArray()).also { routine = it }
    }

    fun test(): Command = Command.build()
        .setStart { stage = Stage.TESTING; controller.reset() }
        .setExecute { read(); hold(FlywheelGains.get()) }
        .requiring(robot.fireM)
        .also { routine = it }

    fun stop() = halt(
        when (stage) {
            Stage.SWEEP, Stage.REFINE -> Stage.STOPPED
            Stage.TESTING -> Stage.DONE
            else -> stage
        }
    )

    private fun halt(newStage: Stage) {
        routine?.cancel()
        routine = null
        robot.fireM.stopMotor()
        power = 0.0
        stage = newStage
    }

    private fun begin() {
        samples.clear()
        points.clear()
        clock.reset()
        bestCost = Double.MAX_VALUE
        tweakNumber = 0
        message = ""
        target = 0.0
        stage = Stage.SWEEP
    }

    private fun sweepStep(sweepPower: Double): Command = Command.build()
        .setStart { stepTimer.reset() }
        .setExecute {
            read()
            setPower(sweepPower)
            samples.add(FlywheelFit.Sample(clock.seconds(), power * volts / FlywheelPIDSV.REF_VOLTS, velocity))
            checkEncoder()
        }
        .setDone { (stepTimer.seconds() > steadyWindow && abs(speedChange()) < steadyTolerance) || stepTimer.seconds() > 6.0 }
        .setEnd {
            val end = average(recent(steadyWindow / 2))
            points.add(FlywheelFit.Point(end.effort, end.velocity, speedChange() / (steadyWindow / 2)))
        }
        .requiring(robot.fireM)

    private fun fitSweep() {
        val fit = FlywheelFit.fit(points, samples)
        if (fit == null) {
            fail("speed did not go up with power")
            return
        }
        val ff = fit.first
        response = fit.second
        best = FlywheelFit.startingGains(ff, response)
        val maxTicks = robot.fireM.motorEx.motorType.achieveableMaxTicksPerSecond
        target = (targetPower * maxTicks).coerceAtMost(0.8 * (1.0 - ff.kS) / ff.kV)
        stage = Stage.REFINE
    }

    private fun settle(): Command = Command.build()
        .setStart { stepTimer.reset(); samples.clear(); controller.reset() }
        .setExecute {
            read()
            hold(candidate)
            samples.add(FlywheelFit.Sample(clock.seconds(), power, velocity))
            checkEncoder()
        }
        .setDone {
            val atSpeed = stepTimer.seconds() > 0.5 && abs(average(recent(0.4)).velocity - target) < target * 0.015
            atSpeed || stepTimer.seconds() > 4.0
        }
        .requiring(robot.fireM)

    private fun fakeShot(): Command = Command.build()
        .setStart { stepTimer.reset() }
        .setExecute { read(); setPower(0.0) }
        .setDone { velocity < target * (1.0 - dipAmount) || stepTimer.seconds() > 2.0 }
        .requiring(robot.fireM)

    private fun recover(): Command = Command.build()
        .setStart { stepTimer.reset(); controller.reset(); lastTime = 0.0 }
        .setExecute {
            read()
            val lastPower = power
            hold(candidate)
            val dt = stepTimer.seconds() - lastTime
            lastTime += dt
            val error = (target - velocity) / target
            val overshoot = (-error - 0.01).coerceAtLeast(0.0)
            // Low error is good, overshoot is worse than being slow, and shaky power is a small penalty
            cost += (abs(error) + 2.0 * overshoot) * dt + 0.002 * abs(power - lastPower)
            checkEncoder()
        }
        .setDone { stepTimer.seconds() > recoverTime }
        .requiring(robot.fireM)

    private fun judge() {
        if (cost < bestCost * 0.95) {
            bestCost = cost
            best = candidate
        }
    }

    private fun finish() {
        FlywheelGains.set(best)
        halt(Stage.DONE)
    }

    private fun fail(reason: String) {
        message = reason
        halt(Stage.FAILED)
    }

    private fun checkEncoder() {
        if (velocity < -50.0) fail("encoder is counting backwards")
        else if (stepTimer.seconds() > 0.9 && velocity < 50.0) fail("no encoder speed")
    }

    private fun read() {
        velocity = robot.fireM.correctedVelocity
        volts = 0.8 * volts + 0.2 * robot.getVolts()
    }

    private fun hold(gains: PIDSV) = setPower(controller.calculate(target, velocity, volts, gains))

    private fun setPower(newPower: Double) {
        power = newPower
        robot.fireM.set(newPower)
    }

    private fun recent(seconds: Double) = samples.takeLastWhile { it.time > clock.seconds() - seconds }

    private fun average(list: List<FlywheelFit.Sample>) = FlywheelFit.Sample(
        clock.seconds(),
        list.map { it.effort }.average(),
        list.map { it.velocity }.average(),
    )

    private fun speedChange(): Double {
        val (older, newer) = recent(steadyWindow).partition { it.time < clock.seconds() - steadyWindow / 2 }
        return average(newer).velocity - average(older).velocity
    }

    fun showDebug(panels: TelemetryManager?) {
        val shown = if (stage == Stage.TESTING || stage == Stage.DONE) FlywheelGains.get() else best
        panels?.apply {
            addLine("=== Flywheel Tuner ===")
            addData("Stage", stage.name)
            if (message.isNotEmpty()) addLine(message)
            if (stage == Stage.SWEEP) addData("Sweep", "${points.size + 1} / ${sweepPowers.size}")
            if (stage == Stage.REFINE) addData("Try", "$tweakNumber / ${tweaks.size}")
            addData("Target", target)
            addData("Velocity", velocity)
            addData("Power", power)
            addData("Volts", volts)
            addLine("")
            addLine(if (stage == Stage.DONE) "=== Paste into FlywheelGains ===" else "=== Gains ===")
            addData("kP", format(shown.kP))
            addData("kI", format(shown.kI))
            addData("kD", format(shown.kD))
            addData("kS", format(shown.kS))
            addData("kV", format(shown.kV))
        }
    }

    private fun format(value: Double) = String.format(Locale.US, "%.7f", value)
}
