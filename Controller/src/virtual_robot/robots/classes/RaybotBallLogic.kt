package virtual_robot.robots.classes

import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.max
import kotlin.math.sin

/*
 * Rules for the Raybot's balls: when the intake collects one, when the catapult throws, and where
 * thrown balls go. These are plain functions with no simulator code, so test/raybot can test them
 * without opening the simulator window (run ./test_raybot.sh).
 *
 * Kotlin notes: functions can live outside any class ("top-level functions"), and a parameter with
 * `= something` has a default value, so callers can leave it out.
 */

/** Which way the catapult throws, relative to the way the robot faces. */
enum class LaunchDirection { FORWARD, BACKWARD }

/**
 * Where a ball is:
 *  - ON_FIELD: rolling around, the robot and walls push it;
 *  - FLYING: in the air after a throw, passes over everything;
 *  - HELD: inside the robot;
 *  - OFF_FIELD: a spare, or out of play.
 */
enum class BallStatus { ON_FIELD, FLYING, HELD, OFF_FIELD }

/**
 * Settings for the balls. Many of these are guesses about the real game and robot:
 * team, please correct them! (`object` = a single shared instance, like a Java class with only statics.)
 */
object RaybotSimSettings {
    /** Ball size, inches. */
    var ballDiameterInches = 5.0

    /** How many balls the robot can hold at once. */
    var capacity = 3

    /** How many balls the "Preload" button puts in the robot before a match. */
    var preload = 1

    /** The team's shooting poses face a wall, so the catapult throws out of the back. */
    var launchDirection = LaunchDirection.BACKWARD

    /** How far a thrown ball flies before it lands, inches. */
    var launchDistanceInches = 60.0

    /** How fast a thrown ball flies, inches per second (only changes how long the flight looks). */
    var launchSpeedInchesPerSec = 120.0

    /** Does the ramp have to be down for the intake to collect? */
    var rampRequired = true

    /** Intake motor velocity (ticks/sec) above which it counts as running inward. The team's code uses +700. */
    var intakeOnThreshold = 300.0

    /** Ramp servo position above which the ramp counts as deployed. The team uses 0.69420 down, 0.0 up. */
    var rampDeployedAbove = 0.35

    /**
     * Where balls start, in Pedro coordinates (inches, 0-144, origin in a corner), the same numbers
     * the team's code uses. Three balls around each "flower", 6 inches apart so they don't overlap.
     */
    val startSpotsPedro: List<Pair<Double, Double>> = listOf(
        120.0 to 95.0, 126.0 to 95.0, 132.0 to 95.0,
        90.0 to 13.0, 96.0 to 13.0, 102.0 to 13.0,
    )
}

/** Half the field width, inches: the sim measures from the field center, so the walls are at ±72. */
private const val HALF_FIELD_INCHES = 72.0

/** Pedro (0-144, corner origin) to sim inches (field center origin). */
fun pedroToSimInches(xPedro: Double, yPedro: Double): Pair<Double, Double> =
    (xPedro - HALF_FIELD_INCHES) to (yPedro - HALF_FIELD_INCHES)

/** Should the intake collect a ball it is touching right now? */
fun shouldCollect(
    ballStatus: BallStatus,
    intakeVelocity: Double,
    rampPosition: Double,
    held: Int,
    s: RaybotSimSettings = RaybotSimSettings,
): Boolean =
    ballStatus == BallStatus.ON_FIELD &&
        intakeVelocity > s.intakeOnThreshold &&
        (rampPosition > s.rampDeployedAbove || !s.rampRequired) &&
        held < s.capacity

/**
 * Does the catapult throw this frame? Only when the clutch goes from engaged to released while the
 * arm was wound down. (The team's TeleOp releases the clutch at INIT with the arm up: no throw.)
 */
fun shouldLaunch(wasEngaged: Boolean, isEngaged: Boolean, armWound: Boolean): Boolean =
    wasEngaged && !isEngaged && armWound

/**
 * Velocity of a thrown ball, inches/sec, in sim coordinates. In the sim a heading of 0 faces +y
 * (up the screen), so the robot faces (-sin h, cos h); BACKWARD throws the opposite way.
 */
fun launchVelocityInchesPerSec(robotHeadingRadians: Double, s: RaybotSimSettings = RaybotSimSettings): Pair<Double, Double> {
    val sign = if (s.launchDirection == LaunchDirection.FORWARD) 1.0 else -1.0
    val speed = s.launchSpeedInchesPerSec * sign
    // + 0.0 turns -0.0 into 0.0 so printed results read cleanly
    return (-sin(robotHeadingRadians) * speed + 0.0) to (cos(robotHeadingRadians) * speed + 0.0)
}

/** How long a thrown ball is in the air, milliseconds. */
fun flightTimeMs(s: RaybotSimSettings = RaybotSimSettings): Double =
    s.launchDistanceInches / s.launchSpeedInchesPerSec * 1000.0

/** Is a ball at (x, y) sim inches touching or past a wall? Then it is out of play. */
fun isOutsideField(xInches: Double, yInches: Double, ballRadiusInches: Double): Boolean =
    abs(xInches) > HALF_FIELD_INCHES - ballRadiusInches || abs(yInches) > HALF_FIELD_INCHES - ballRadiusInches

/**
 * How many spares "Preload" should put into a robot already holding [held] balls: it tops the robot
 * up to [RaybotSimSettings.preload], so pressing Preload twice doesn't load twice. Never more than
 * fits or than there are spares.
 */
fun preloadCount(held: Int, sparesAvailable: Int, s: RaybotSimSettings = RaybotSimSettings): Int =
    max(0, minOf(s.preload - held, s.capacity - held, sparesAvailable))
