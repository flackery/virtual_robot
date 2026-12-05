package virtual_robot.games

import virtual_robot.controller.Game
import virtual_robot.game_elements.classes.Ball
import virtual_robot.robots.classes.BallStatus
import virtual_robot.robots.classes.RaybotSimSettings
import virtual_robot.robots.classes.pedroToSimInches

/**
 * The Raybotics season game, simplified: balls on the field for the Raybot to collect and throw.
 * No goals or scoring, no human player. The field picture and outer walls are virtual_robot's own.
 */
class RaybotBioBuzz : Game() {

    override fun initialize() {
        super.initialize()     // creates the Ball instances (from Ball's @GameElementConfig)
        Ball.balls.clear()
        Ball.balls.addAll(gameElements.filterIsInstance<Ball>())
    }

    /** All balls off the field, then one ball on each start spot from RaybotSimSettings. */
    override fun resetGameElements() {
        for (b in Ball.balls) b.setStatus(BallStatus.OFF_FIELD)
        for ((ball, spot) in Ball.balls.zip(RaybotSimSettings.startSpotsPedro)) {
            val (x, y) = pedroToSimInches(spot.first, spot.second)
            ball.setStatus(BallStatus.ON_FIELD)
            ball.setLocationInches(x, y)
        }
        updateDisplay()
    }

    override fun hasHumanPlayer() = false
    override fun isHumanPlayerAuto() = false
    override fun setHumanPlayerAuto(selected: Boolean) {}
    override fun updateHumanPlayerState(millis: Double) {}
}
