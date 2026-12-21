package org.firstinspires.ftc.teamcode.config.util

import kotlin.math.max
import kotlin.math.min
import kotlin.math.pow

/** The math behind the flywheel tuner effort is motor power scaled to 12V */
object FlywheelFit {
    data class Sample(val time: Double, val effort: Double, val velocity: Double)
    data class Point(val effort: Double, val velocity: Double, val acceleration: Double)
    data class Feedforward(val kS: Double, val kV: Double)
    data class Response(val timeConstant: Double, val delay: Double)

    fun fit(points: List<Point>, samples: List<Sample>): Pair<Feedforward, Response>? {
        var ff = feedforward(points) ?: return null
        var response = response(samples, ff)
        repeat(2) {
            val settled = points.map { it.copy(velocity = it.velocity + it.acceleration * response.timeConstant) }
            ff = feedforward(settled) ?: return null
            response = response(samples, ff)
        }
        return Pair(ff, response)
    }

    private fun feedforward(points: List<Point>): Feedforward? {
        if (points.size < 2) return null
        val meanV = points.map { it.velocity }.average()
        val meanE = points.map { it.effort }.average()
        val spread = points.sumOf { (it.velocity - meanV).pow(2) }
        if (spread < 1.0) return null
        val kV = points.sumOf { (it.velocity - meanV) * (it.effort - meanE) } / spread
        val kS = meanE - kV * meanV
        if (kV <= 0.0) return null
        if (kS >= 0.0) return Feedforward(kS, kV)
        return Feedforward(0.0, points.sumOf { it.velocity * it.effort } / points.sumOf { it.velocity.pow(2) })
    }

    private fun response(samples: List<Sample>, ff: Feedforward): Response {
        var best = Response(1.0, 0.05)
        var bestError = Double.MAX_VALUE
        fun search(timeConstants: List<Double>, delays: List<Double>) {
            for (t in timeConstants) for (d in delays) {
                val error = simError(samples, ff, t, d)
                if (error < bestError) { bestError = error; best = Response(t, d) }
            }
        }
        search(List(24) { 0.1 * 1.2.pow(it) }, List(11) { it * 0.02 })
        val rough = best
        search(List(13) { rough.timeConstant * (0.82 + 0.03 * it) }, List(9) { max(0.0, rough.delay + (it - 4) * 0.005) })
        return best
    }

    fun startingGains(ff: Feedforward, response: Response): PIDSV {
        val delay = max(response.delay, 0.03)
        val kP = ff.kV * response.timeConstant / (2.0 * delay)
        val kI = kP / min(response.timeConstant, 8.0 * delay)
        return PIDSV(kP, kI, 0.0, ff.kS, ff.kV)
    }

    private fun simError(samples: List<Sample>, ff: Feedforward, timeConstant: Double, delay: Double): Double {
        var velocity = samples.first().velocity
        var error = 0.0
        var delayed = 0
        for (i in 1 until samples.size) {
            val dt = samples[i].time - samples[i - 1].time
            while (delayed + 1 < i && samples[delayed + 1].time <= samples[i - 1].time - delay) delayed++
            val effort = if (samples[delayed].time <= samples[i - 1].time - delay) samples[delayed].effort else 0.0
            val settled = max(0.0, (effort - ff.kS) / ff.kV)
            velocity += (settled - velocity) * min(1.0, dt / timeConstant)
            error += (velocity - samples[i].velocity).pow(2) * dt
        }
        return error
    }
}
