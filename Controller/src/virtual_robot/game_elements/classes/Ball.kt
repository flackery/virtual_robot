package virtual_robot.game_elements.classes

import javafx.fxml.FXML
import javafx.scene.shape.Circle
import org.dyn4j.collision.CategoryFilter
import org.dyn4j.dynamics.BodyFixture
import virtual_robot.controller.Filters
import virtual_robot.controller.GameElementConfig
import virtual_robot.controller.VirtualField
import virtual_robot.controller.VirtualGameElement
import virtual_robot.dyn4j.Dyn4jUtil
import virtual_robot.dyn4j.FixtureData
import virtual_robot.games.RaybotBioBuzz
import virtual_robot.robots.classes.BallStatus
import virtual_robot.robots.classes.RaybotSimSettings
import virtual_robot.robots.classes.flightTimeMs
import virtual_robot.robots.classes.isOutsideField

/**
 * A ball the Raybot can collect with its intake and throw with its catapult (Kotlin version of
 * virtual_robot's Ring). Its [status] decides how it behaves:
 *  - ON_FIELD: a normal physics body; the robot pushes it, it bounces off walls, friction slows it.
 *  - FLYING: in the air after a throw; collides with nothing, no friction; lands after flightTimeMs().
 *  - HELD / OFF_FIELD: taken out of the physics world and off the screen.
 *
 * Status changes add or remove the body from the physics world, which must not happen while the
 * world is being stepped (inside collision listeners). Listeners call [requestStatus]; the change
 * is applied in the next [updateState].
 */
@GameElementConfig(name = "Ball", filename = "ball", forGame = RaybotBioBuzz::class, numInstances = 20)
class Ball : VirtualGameElement() {

    companion object {
        /** All balls in the game (filled by RaybotBioBuzz.initialize). */
        val balls: MutableList<Ball> = mutableListOf()

        /** Balls not in play: they can be preloaded into the robot. */
        fun spares(): List<Ball> = balls.filter { it.status == BallStatus.OFF_FIELD }

        // Collision category bit for balls: its own bit, different from Ring's 2048
        private const val BALL_CATEGORY = 4096L
        private val NORMAL_FILTER = CategoryFilter(BALL_CATEGORY, Filters.MASK_ALL)
        private val FLYING_FILTER = CategoryFilter(BALL_CATEGORY, 0)   // collides with nothing

        // Builder's choices (spec: "left to the builder"):
        private const val ROLLING_DAMPING = 3.0     // floor friction: a ball pushed or landed rolls to a stop in ~1 s
        private const val LANDING_SPEED_FACTOR = 0.3 // a landed ball keeps 30% of its flight speed and rolls out
        private const val BOUNCE = 0.3              // restitution: a little bounce off walls and the robot
        private const val FXML_PIXELS_PER_INCH = 75.0 / 18.0 // the .fxml files are drawn at 600 pixels per field
    }

    // The circle from ball.fxml (`@field:FXML` puts the annotation on the Java field FXMLLoader fills in)
    @field:FXML
    private lateinit var ballCircle: Circle

    private lateinit var fixture: BodyFixture

    private var currentStatus = BallStatus.OFF_FIELD
    private var nextStatus = BallStatus.OFF_FIELD
    private var flightMsLeft = 0.0

    /** Where the ball is now (see the class comment). */
    val status: BallStatus get() = currentStatus

    override fun setUpBody() {
        // Size the drawing to the setting first, so the physics body made from it matches
        ballCircle.radius = RaybotSimSettings.ballDiameterInches / 2.0 * FXML_PIXELS_PER_INCH
        elementBody = Dyn4jUtil.createBody(ballCircle, this, 0.0, 0.0, FixtureData(NORMAL_FILTER, 1.0, BOUNCE, 0.0))
        fixture = elementBody.getFixture(0)
        setStatus(BallStatus.OFF_FIELD)
    }

    /** Change status now. Not from collision listeners: use [requestStatus] there. */
    fun setStatus(s: BallStatus) {
        currentStatus = s
        nextStatus = s
        setOnField(s == BallStatus.ON_FIELD || s == BallStatus.FLYING)
        if (s == BallStatus.FLYING) {
            elementBody.linearDamping = 0.0
            fixture.filter = FLYING_FILTER
        } else {
            elementBody.linearDamping = ROLLING_DAMPING
            fixture.filter = NORMAL_FILTER
        }
    }

    /** Change status at the next [updateState]: safe to call from collision listeners. */
    fun requestStatus(s: BallStatus) {
        nextStatus = s
    }

    /** Throw the ball: it flies from (x, y) at (vx, vy) (inches, inches/sec, sim coordinates), then lands. */
    @Synchronized
    fun launch(xInches: Double, yInches: Double, vxInPerSec: Double, vyInPerSec: Double) {
        setStatus(BallStatus.FLYING)
        setLocationInches(xInches, yInches)
        elementBody.setLinearVelocity(vxInPerSec / VirtualField.INCHES_PER_METER, vyInPerSec / VirtualField.INCHES_PER_METER)
        flightMsLeft = flightTimeMs()
    }

    @Synchronized
    override fun updateState(millis: Double) {
        val t = elementBody.transform
        x = t.translationX * VirtualField.PIXELS_PER_METER
        y = t.translationY * VirtualField.PIXELS_PER_METER
        headingRadians = t.rotationAngle

        if (currentStatus == BallStatus.FLYING && nextStatus == BallStatus.FLYING) {
            flightMsLeft -= millis
            if (flightMsLeft <= 0) land()
            return
        }
        if (nextStatus != currentStatus) setStatus(nextStatus)
    }

    /** End of a flight: roll on from where it came down, or out of play if that's at/over a wall. */
    private fun land() {
        val xInches = x / VirtualField.PIXELS_PER_INCH
        val yInches = y / VirtualField.PIXELS_PER_INCH
        if (isOutsideField(xInches, yInches, RaybotSimSettings.ballDiameterInches / 2.0)) {
            setStatus(BallStatus.OFF_FIELD)
        } else {
            val v = elementBody.linearVelocity.copy().multiply(LANDING_SPEED_FACTOR)
            setStatus(BallStatus.ON_FIELD)
            elementBody.linearVelocity = v
        }
    }
}
