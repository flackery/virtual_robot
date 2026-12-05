package virtual_robot.robots.classes

import com.qualcomm.hardware.CommonOdometry
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriverInternal
import com.qualcomm.robotcore.hardware.DcMotorControllerImpl
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.hardware.DcMotorExImpl
import com.qualcomm.robotcore.hardware.Servo
import com.qualcomm.robotcore.hardware.ServoImpl
import com.qualcomm.robotcore.hardware.TouchSensor
import com.qualcomm.robotcore.hardware.TouchSensorImpl
import com.qualcomm.robotcore.hardware.configuration.MotorType
import javafx.fxml.FXML
import javafx.scene.text.Text
import org.dyn4j.dynamics.Body
import org.dyn4j.dynamics.BodyFixture
import org.dyn4j.geometry.Rectangle
import org.dyn4j.geometry.Transform
import org.dyn4j.geometry.Vector2
import org.dyn4j.world.NarrowphaseCollisionData
import org.dyn4j.world.listener.CollisionListenerAdapter
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit
import virtual_robot.controller.BotConfig
import virtual_robot.controller.Game
import virtual_robot.controller.VirtualField
import virtual_robot.game_elements.classes.Ball
import virtual_robot.games.RaybotBioBuzz
import virtual_robot.robots.ControlsElements
import virtual_robot.util.Vel2D
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.min

/**
 * Simulated version of the Raybotics robot (rayboticsrhs-collab/FtcRobotController), written in Kotlin.
 *
 * It is the stock MecDynamic Bot (the chassis virtual_robot recommends and tunes Pedro for) with:
 *  - the team's hardware names added as aliases for the drive motors and Pinpoint, so the
 *    team's OpModes and Pedro Constants run unmodified;
 *  - the team's mechanism hardware (intake, catapult retract motor, clutch servo, ramp servo,
 *    limit switch), which have no graphics but behave well enough for the code to run;
 *  - a Pinpoint that moves the robot on screen when the OpMode sets the pose;
 *  - balls (RaybotBioBuzz game): the intake collects them, the catapult throws them, and the number
 *    held is shown on the robot. The rules and settings are in RaybotBallLogic.kt.
 *
 * Catapult model: when the clutch servo ("blastOff") is at the RELEASED position the arm springs
 * up (fires). When it is ENGAGED, the retract motor winds the arm down; after
 * CATAPULT_TRAVEL_TICKS of motor travel the arm reaches the bottom. The limit switch is wired
 * normally-closed on the real robot, so isPressed() is TRUE while the arm is up and FALSE once it
 * is down at the bottom, which is how RaybotRatchet/AutoZephyr read it.
 *
 * Kotlin notes for Java readers:
 *  - `class RaybotSim : MecDynamicBot()` is Kotlin for `class RaybotSim extends MecDynamicBot`.
 *  - `val` is a variable that can't be reassigned (like Java `final`); `var` can change.
 *  - Types come after the name (`armTicks: Double`) and are often left out when obvious.
 *  - Kotlin code calls the Java simulator classes (and Java calls this class) with no glue code.
 */
@BotConfig(name = "Raybot (Raybotics)", filename = "raybot")
class RaybotSim : MecDynamicBot(), ControlsElements {

    // A companion object holds what Java would make `static`.
    // `const val` is a compile-time constant, like Java `static final double`.
    companion object {
        // Values copied from the team's RaybotRatchet.java
        private const val CLUTCH_ENGAGED_POSITION = 0.05
        private const val CLUTCH_RELEASED_POSITION = 0.2
        // Must be below the team's MAX_FULL_RETRACT_TICKS failsafe (1300) so the switch, not the failsafe, stops it
        private const val CATAPULT_TRAVEL_TICKS = 1000.0

        // Ball handling sizes, inches (robot is 18 x 18; the robot's front is +y in its own frame)
        private const val INTAKE_WIDTH = 14.0
        private const val INTAKE_DEPTH = 4.0
        private const val INTAKE_CENTER_FORWARD = 8.0   // spans 6..10 in: pokes 1 in past the front bumper
        private const val LAUNCH_START_DISTANCE = 9.0   // thrown balls start at the robot's back (or front) edge
        private const val LAUNCH_SPREAD = 3.0           // sideways gap between balls thrown together
    }

    private val mechanismController = DcMotorControllerImpl()

    // `lateinit` = "this gets a value later (in initialize()), not in the constructor".
    // Kotlin otherwise requires every non-null variable to have a value right away.
    private lateinit var intakeMotor: DcMotorExImpl
    private lateinit var retractMotor: DcMotorExImpl
    private lateinit var blastOff: ServoImpl
    private lateinit var rampServo: ServoImpl
    private lateinit var limitSwitch: TouchSensorImpl

    private var armTicks = 0.0              // 0 = arm up (fired), CATAPULT_TRAVEL_TICKS = loaded
    private var lastRetractPosition = 0.0
    private var wasEngaged = false          // clutch state last frame, to spot the moment it releases

    // Balls inside the robot, and a ball the intake touched during the physics step (loaded after it)
    private val held = mutableListOf<Ball>()
    private var ballToLoad: Ball? = null    // `Ball?` = may be null; Kotlin makes you check before using it
    private lateinit var intakeFixture: BodyFixture

    // Held-ball count drawn on the robot (raybot.fxml)
    @field:FXML
    private lateinit var heldText: Text

    override fun createHardwareMap() {
        super.createHardwareMap()

        // Team names -> same simulated devices as the stock names
        hardwareMap.setActive(true)
        hardwareMap.put("frontLeftDrive", hardwareMap.get(DcMotorEx::class.java, "front_left_motor"))
        hardwareMap.put("frontRightDrive", hardwareMap.get(DcMotorEx::class.java, "front_right_motor"))
        hardwareMap.put("backLeftDrive", hardwareMap.get(DcMotorEx::class.java, "back_left_motor"))
        hardwareMap.put("backRightDrive", hardwareMap.get(DcMotorEx::class.java, "back_right_motor"))

        // Swap the stock Pinpoint for one that also moves the simulated robot when the code sets the pose
        val stockPinpoint = hardwareMap.get(GoBildaPinpointDriverInternal::class.java, "pinpoint")
        hardwareMap.remove("pinpoint", stockPinpoint)
        val pinpoint = PlacingPinpoint()
        hardwareMap.put("pinpoint", pinpoint)
        hardwareMap.put("pinPoint", pinpoint)
        hardwareMap.setActive(false)

        // Team mechanisms
        hardwareMap.put("intakeMotor", DcMotorExImpl(MotorType.Neverest40, mechanismController, 0))
        hardwareMap.put("retractMotor", DcMotorExImpl(MotorType.Neverest40, mechanismController, 1))
        hardwareMap.put("blastOff", ServoImpl())
        hardwareMap.put("rampServo", ServoImpl())
        hardwareMap.put("limitSwitch", TouchSensorImpl())
    }

    /**
     * Pinpoint that, when the OpMode sets the pose (e.g. follower.setPose(start)), also moves the
     * simulated robot to that spot on the field, so you don't have to click it into place.
     * Pedro uses 0-144 inch field coordinates (origin in a corner, heading 0 = +x);
     * virtual_robot uses inches from field center with heading 0 = facing up the screen.
     *
     * `inner` lets this class use the RaybotSim it belongs to (like a non-static Java inner class).
     */
    private inner class PlacingPinpoint : GoBildaPinpointDriverInternal() {
        // Deliberately not @Synchronized: placeAt() takes the robot's lock, and holding both locks could deadlock
        override fun setPosition(pos: Pose2D) {
            placeAt(pos)
            super.setPosition(pos)
        }
    }

    @Synchronized
    private fun placeAt(pedroPose: Pose2D) {
        val xInches = pedroPose.getX(DistanceUnit.INCH) - VirtualField.HALF_FIELD_WIDTH_INCHES
        val yInches = pedroPose.getY(DistanceUnit.INCH) - VirtualField.HALF_FIELD_WIDTH_INCHES
        x = xInches * VirtualField.PIXELS_PER_INCH
        y = yInches * VirtualField.PIXELS_PER_INCH
        headingRadians = AngleUnit.normalizeRadians(pedroPose.getHeading(AngleUnit.RADIANS) - PI / 2.0)
        constrainToBoundaries()

        // `?.let { }` runs the block only if chassisBody isn't null; inside it the body is called `body`
        chassisBody?.let { body ->
            val t = Transform()
            t.rotate(headingRadians)
            t.translate(x / VirtualField.PIXELS_PER_METER, y / VirtualField.PIXELS_PER_METER)
            body.transform = t                  // Kotlin turns Java setTransform(t) into a property
            body.setLinearVelocity(0.0, 0.0)
            body.angularVelocity = 0.0
            body.clearAccumulatedForce()
            body.clearAccumulatedTorque()
        }

        // Tell the shared odometry the robot's true pose moved, so the Pinpoint's next reading is consistent
        val stopped = Vel2D(DistanceUnit.METER, 0.0, 0.0, UnnormalizedAngleUnit.RADIANS, 0.0)
        CommonOdometry.getInstance().update(
            Pose2D(
                DistanceUnit.METER, x / VirtualField.PIXELS_PER_METER, y / VirtualField.PIXELS_PER_METER,
                AngleUnit.RADIANS, headingRadians
            ),
            stopped,
            stopped
        )

        // "%.1f".format(...) is Kotlin's String.format
        println(
            "RaybotSim: placed robot at Pedro (%.1f, %.1f, %.0f deg)".format(
                pedroPose.getX(DistanceUnit.INCH), pedroPose.getY(DistanceUnit.INCH),
                pedroPose.getHeading(AngleUnit.DEGREES)
            )
        )
    }

    override fun initialize() {
        super.initialize()
        hardwareMap.setActive(true)
        // `as` is a cast, like Java's (DcMotorExImpl) ...
        intakeMotor = hardwareMap.get(DcMotorEx::class.java, "intakeMotor") as DcMotorExImpl
        retractMotor = hardwareMap.get(DcMotorEx::class.java, "retractMotor") as DcMotorExImpl
        blastOff = hardwareMap.get(Servo::class.java, "blastOff") as ServoImpl
        rampServo = hardwareMap.get(Servo::class.java, "rampServo") as ServoImpl
        limitSwitch = hardwareMap.get(TouchSensor::class.java, "limitSwitch") as TouchSensorImpl
        hardwareMap.setActive(false)
        limitSwitch.update(true) // arm starts up

        // Intake: a "sensor" fixture across the front. It notices balls touching it without pushing them.
        intakeFixture = chassisBody.addFixture(
            Rectangle(INTAKE_WIDTH / VirtualField.INCHES_PER_METER, INTAKE_DEPTH / VirtualField.INCHES_PER_METER)
        )
        intakeFixture.shape.translate(0.0, INTAKE_CENTER_FORWARD / VirtualField.INCHES_PER_METER)
        intakeFixture.isSensor = true

        // `object : X() { ... }` is Kotlin's anonymous class, like Java's `new X() { ... }`
        world.addCollisionListener(object : CollisionListenerAdapter<Body, BodyFixture>() {
            override fun collision(collision: NarrowphaseCollisionData<Body, BodyFixture>): Boolean =
                handleIntakeCollision(collision)
        })
    }

    /**
     * Called by the physics engine during its step. Bodies can't be removed mid-step, so a ball to
     * collect is only remembered here and loaded in updateStateAndSensors.
     * Returns false to tell the engine to ignore this contact.
     */
    private fun handleIntakeCollision(collision: NarrowphaseCollisionData<Body, BodyFixture>): Boolean {
        val other = when (intakeFixture) {
            collision.fixture1 -> collision.body2
            collision.fixture2 -> collision.body1
            else -> return true                  // not the intake: let the physics handle it normally
        }
        val ball = other.userData as? Ball ?: return true   // `as?` = cast, or null if it isn't a Ball
        if (ballToLoad == null &&
            shouldCollect(ball.status, intakeMotor.velocity, rampServo.internalPosition, held.size)
        ) {
            ballToLoad = ball
        }
        return false
    }

    @Synchronized
    override fun updateStateAndSensors(millis: Double) {
        super.updateStateAndSensors(millis)

        intakeMotor.update(millis)
        retractMotor.update(millis)

        val retractPosition = retractMotor.actualPosition   // Java getActualPosition() reads like a property
        val delta = abs(retractPosition - lastRetractPosition)
        lastRetractPosition = retractPosition

        // Load a ball the intake touched during this step's physics
        ballToLoad?.let { ball ->
            ball.setStatus(BallStatus.HELD)
            held.add(ball)
            ballToLoad = null
        }

        val clutch = blastOff.internalPosition
        val clutchEngaged = abs(clutch - CLUTCH_ENGAGED_POSITION) < abs(clutch - CLUTCH_RELEASED_POSITION)
        val armWound = armTicks >= CATAPULT_TRAVEL_TICKS      // before a release below resets armTicks

        // In Kotlin, `if` is an expression: it produces a value you can assign
        armTicks = if (clutchEngaged) {
            min(CATAPULT_TRAVEL_TICKS, armTicks + delta)   // engaged: motor winds it down
        } else {
            0.0                                             // released: arm springs up
        }

        // Normally-closed switch: "pressed" until the arm reaches the bottom
        limitSwitch.update(armTicks < CATAPULT_TRAVEL_TICKS)

        if (shouldLaunch(wasEngaged, clutchEngaged, armWound)) launchHeldBalls()
        wasEngaged = clutchEngaged
    }

    /** Throw every held ball, side by side, from the robot's back (or front) edge. */
    private fun launchHeldBalls() {
        val (vx, vy) = launchVelocityInchesPerSec(headingRadians)
        val forward = if (RaybotSimSettings.launchDirection == LaunchDirection.FORWARD) 1.0 else -1.0
        // `forEachIndexed` loops with the position in the list: 1 ball -> offset 0; 2 -> -1.5, +1.5; 3 -> -3, 0, +3
        held.forEachIndexed { i, ball ->
            val sideways = (i - (held.size - 1) / 2.0) * LAUNCH_SPREAD
            // Robot frame (sideways, forward) inches -> world inches
            val start = chassisBody.getWorldPoint(
                Vector2(sideways, forward * LAUNCH_START_DISTANCE).multiply(1.0 / VirtualField.INCHES_PER_METER)
            ).multiply(VirtualField.INCHES_PER_METER)
            ball.launch(start.x, start.y, vx, vy)
        }
        held.clear()
    }

    /** "Preload" button (before INIT): top the robot up with spare balls. */
    @Synchronized
    override fun preloadElements(game: Game) {
        if (game !is RaybotBioBuzz) return      // `!is` = "is not an instance of"
        Ball.spares().take(preloadCount(held.size, Ball.spares().size)).forEach { ball ->
            ball.setStatus(BallStatus.HELD)
            held.add(ball)
        }
        updateDisplay()
    }

    /** "Reset game elements" button: the robot drops what it holds (the balls go back to spares). */
    @Synchronized
    override fun clearLoadedElements(game: Game) {
        if (game !is RaybotBioBuzz) return
        held.forEach { it.setStatus(BallStatus.OFF_FIELD) }
        held.clear()
        ballToLoad = null
        updateDisplay()
    }

    @Synchronized
    override fun updateDisplay() {
        super.updateDisplay()
        heldText.text = held.size.toString()
        heldText.isVisible = held.isNotEmpty()
    }

    override fun powerDownAndReset() {
        super.powerDownAndReset()
        intakeMotor.stopAndReset()
        retractMotor.stopAndReset()
        armTicks = 0.0
        lastRetractPosition = 0.0
        limitSwitch.update(true)
    }
}
