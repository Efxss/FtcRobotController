package org.firstinspires.ftc.teamcode.config

import com.bylazar.telemetry.PanelsTelemetry
import com.bylazar.telemetry.TelemetryManager
import com.pedropathing.api.PoseFactory
import com.pedropathing.follower.Follower
import com.pedropathing.ivy.Command
import com.pedropathing.ivy.commands.Commands
import com.pedropathing.ivy.groups.Groups
import com.pedropathing.math.Pose
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver
import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.hardware.PwmControl
import com.qualcomm.robotcore.hardware.VoltageSensor
import com.seattlesolvers.solverslib.controller.PIDFController
import com.seattlesolvers.solverslib.hardware.motors.Motor
import com.seattlesolvers.solverslib.hardware.motors.MotorEx
import com.seattlesolvers.solverslib.hardware.motors.MotorGroup
import com.seattlesolvers.solverslib.hardware.servos.ServoEx
import com.seattlesolvers.solverslib.util.InterpLUT
import org.firstinspires.ftc.teamcode.config.pedroPathing.Constants
import org.firstinspires.ftc.teamcode.config.subSystem.TurretSS

class Robot(
    private val hardwareMap: HardwareMap,
) {
    // Classes
    class LED(hardwareMap: HardwareMap) {
        private val led: ServoEx = ServoEx(hardwareMap, "LED").setCachingTolerance(0.05)
        init { led.setPwm(PwmControl.PwmRange(500.0, 2500.0)) }

        fun red() = led.set(LEDColor.RED.pos)
        fun orange() = led.set(LEDColor.ORANGE.pos)
        fun yellow() = led.set(LEDColor.YELLOW.pos)
        fun sage() = led.set(LEDColor.SAGE.pos)
        fun green() = led.set(LEDColor.GREEN.pos)
        fun azure() = led.set(LEDColor.AZURE.pos)
        fun blue() = led.set(LEDColor.BLUE.pos)
        fun indigo() = led.set(LEDColor.INDIGO.pos)
        fun violet() = led.set(LEDColor.VIOLET.pos)
        fun white() = led.set(LEDColor.WHITE.pos)
        fun off() = led.set(0.0)

        fun flash(count: Int, color: Robot.LEDColor): Command {
            return Groups.repeat(Groups.sequential(Commands.instant { led.set(color.pos) }, Commands.waitMs(500.0), Commands.instant { off() }), count)
        }
    }
    enum class LEDColor(val pos: Double) {
        RED(0.301),
        ORANGE(0.333),
        YELLOW(0.388),
        SAGE(0.444),
        GREEN(0.5),
        AZURE(0.555),
        BLUE(0.611),
        INDIGO(0.666),
        VIOLET(0.722),
        WHITE(1.0)
    }
    enum class Alliance {BLUE, RED}
    enum class FieldHalf {TOP,BOTTOM}
    // PedroPathing and Panels
    var panels: TelemetryManager? = null
    fun initPanels() { panels = PanelsTelemetry.telemetry }
    lateinit var follower: Follower
    var p: PoseFactory = PoseFactory.degrees()
    val bottomRedRefPose: Pose = Pose(58.0,54.0)
    val topRedRefPose: Pose = Pose(58.0,85.0)
    val bottomBlueRefPose: Pose = Pose(84.0,54.0)
    val topBlueRefPose: Pose = Pose(84.0,85.0)
    fun initPedro() {
        follower = Constants.create(hardwareMap)
        pnpt.setYawScalar(1.0015)
    }
    // Hardware

    val led by lazy { LED(hardwareMap) }
    val voltageSensor by lazy {  hardwareMap.voltageSensor.iterator().next() as VoltageSensor }
    val pnpt by lazy { hardwareMap["pnpt"] as GoBildaPinpointDriver } // CH I2C 2

    // Intake

    var intakeMCT: Double = 0.1
    val intakeFull = 0.1
    val intakeFireFull = 0.3
    val intakeFireNonFull = 0.6
    val intakeDef = 0.5
    val intakeM1 by lazy { MotorEx(hardwareMap,"intake1",Motor.GoBILDA.BARE).setCachingTolerance(intakeMCT) as MotorEx }; // CH Motor 0
    val intakeM2 by lazy { MotorEx(hardwareMap,"intake2",Motor.GoBILDA.BARE).setCachingTolerance(intakeMCT) as MotorEx }; // CH Motor 0
    val intakeMG by lazy { MotorGroup(intakeM1, intakeM2) }
    val transferM by lazy { MotorEx(hardwareMap, "transfer", Motor.GoBILDA.BARE) as MotorEx } // CH Motor 1 maybe
    var intakeMPIDF = PIDFController(0.0005, 0.0, 0.000, 0.00035)

    // Shooter
    val fireM by lazy { MotorEx(hardwareMap,"fire",Motor.GoBILDA.BARE).setCachingTolerance(0.001) as MotorEx }
    val hoodDS by lazy { ServoEx(hardwareMap, "hood").setCachingTolerance(0.0) as ServoEx } // CH Servo 2
    val pollenBS by lazy { ServoEx(hardwareMap, "pollen").setCachingTolerance(0.1) as ServoEx } // CH Servo 0
    var fireMPIDF = PIDFController(0.04, 0.0, 0.0004, 0.0004)

    // Turret
    val turretM by lazy { MotorEx(hardwareMap, "turret", Motor.GoBILDA.RPM_312).setCachingTolerance(0.001) as MotorEx }
    val turret by lazy { TurretSS(this) }

    // Flower DeScorer
    val flowerDS by lazy { ServoEx(hardwareMap,"fds").setCachingTolerance(0.3) as ServoEx }  // CH Servo 1

    // Tables and refs

    // Flywheel Power
    val fireTab = InterpLUT()

    // Hood Angle
    val fireHoodTab = InterpLUT()

    // Objects, Classes and Functions

    fun getVolts(): Double = this.voltageSensor.voltage

    fun genTab() {
        // Flywheel Power
        fireTab.apply {
            add(32.0, 0.73)
            add(36.0, 0.75)
            add(45.0, 0.78)
            add(49.0, 0.79)
            add(54.0, 0.81)
        }.createLUT()

        // Hood Angle
        fireHoodTab.apply {
            add(32.0, 0.0)
            add(36.0, 0.01)
            add(45.0, 0.07)
            add(49.0, 0.105)
            add(54.0, 0.108)
        }.createLUT()
        // OLD
        // Flywheel Power
        //fireTab.apply {
        //    add(27.5, 0.75)
        //    add(40.0, 0.76)
        //    add(45.0, 0.78)
        //    add(47.9, 0.79)
        //    add(56.68, 0.8)
        //    add(99.85, 0.8)
        //}.createLUT()

        //// Hood Angle
        //fireHoodTab.apply {
        //    add(27.5, 0.0)
        //    add(40.0, 0.07)
        //    add(45.0, 0.07)
        //    add(47.9, 0.16)
        //    add(56.68, 0.165)
        //    add(95.85, 0.16)
        //}.createLUT()
    }
}