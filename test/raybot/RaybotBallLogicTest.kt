package virtual_robot.robots.classes

import kotlin.math.PI
import kotlin.math.abs
import kotlin.test.assertEquals
import kotlin.test.assertFalse
import kotlin.test.assertTrue

// Plain main() test runner: each test throws (AssertionError) on failure, which makes the JVM exit non-zero.

private fun assertNear(expected: Pair<Double, Double>, actual: Pair<Double, Double>, name: String) {
    assertTrue(
        abs(expected.first - actual.first) < 1e-9 && abs(expected.second - actual.second) < 1e-9,
        "$name: expected $expected, got $actual"
    )
}

/** Runs [block] with a settings change, then puts the setting back even if the test fails. */
private fun <T> withSetting(get: () -> T, set: (T) -> Unit, value: T, block: () -> Unit) {
    val old = get()
    set(value)
    try { block() } finally { set(old) }
}

fun pedroMapping() {
    assertNear(13.1 to 59.8, pedroToSimInches(85.1, 131.8), "pedroMapping")
}

fun collectsWhenIntakeInAndRampDown() {
    assertTrue(shouldCollect(BallStatus.ON_FIELD, 700.0, 0.6942, 0))
}

fun noCollectWhenIntakeReversedOrStopped() {
    assertFalse(shouldCollect(BallStatus.ON_FIELD, -700.0, 0.6942, 0), "reversed")
    assertFalse(shouldCollect(BallStatus.ON_FIELD, 0.0, 0.6942, 0), "stopped")
}

fun noCollectWhenRampUp() {
    assertFalse(shouldCollect(BallStatus.ON_FIELD, 700.0, 0.0, 0), "ramp up")
    withSetting({ RaybotSimSettings.rampRequired }, { RaybotSimSettings.rampRequired = it }, false) {
        assertTrue(shouldCollect(BallStatus.ON_FIELD, 700.0, 0.0, 0), "ramp not required")
    }
}

fun noCollectWhenFull() {
    assertFalse(shouldCollect(BallStatus.ON_FIELD, 700.0, 0.6942, 3))
}

fun flyingBallNotCollectable() {
    for (s in listOf(BallStatus.FLYING, BallStatus.HELD, BallStatus.OFF_FIELD)) {
        assertFalse(shouldCollect(s, 700.0, 0.6942, 0), "status $s")
    }
}

fun launchesOnRelease() {
    assertTrue(shouldLaunch(wasEngaged = true, isEngaged = false, armWound = true))
}

fun noLaunchWhenArmNotWound() {
    assertFalse(shouldLaunch(wasEngaged = true, isEngaged = false, armWound = false))
}

fun noLaunchWithoutTransition() {
    assertFalse(shouldLaunch(wasEngaged = false, isEngaged = false, armWound = true), "stays released")
    assertFalse(shouldLaunch(wasEngaged = true, isEngaged = true, armWound = true), "stays engaged")
}

fun backwardLaunchFacingUp() {
    assertNear(0.0 to -120.0, launchVelocityInchesPerSec(0.0), "backward")
    withSetting({ RaybotSimSettings.launchDirection }, { RaybotSimSettings.launchDirection = it }, LaunchDirection.FORWARD) {
        assertNear(0.0 to 120.0, launchVelocityInchesPerSec(0.0), "forward")
    }
}

fun backwardLaunchFacingRight() {
    assertNear(-120.0 to 0.0, launchVelocityInchesPerSec(-PI / 2), "backward facing +x")
}

fun flightTime() {
    assertEquals(500.0, flightTimeMs(), 1e-9)
}

fun landingOutsideFieldIsOutOfPlay() {
    assertFalse(isOutsideField(0.0, 0.0, 2.5), "center")
    assertTrue(isOutsideField(71.0, 0.0, 2.5), "against right wall")
    assertTrue(isOutsideField(0.0, -80.0, 2.5), "beyond bottom wall")
}

fun preloadRespectsCapacity() {
    assertEquals(1, preloadCount(held = 0, sparesAvailable = 10), "empty robot")
    assertEquals(0, preloadCount(held = 3, sparesAvailable = 10), "full robot")
    assertEquals(0, preloadCount(held = 1, sparesAvailable = 10), "pressed Preload twice: stays at preload")
    withSetting({ RaybotSimSettings.preload }, { RaybotSimSettings.preload = it }, 3) {
        assertEquals(1, preloadCount(held = 2, sparesAvailable = 10), "only room for 1")
    }
    assertEquals(0, preloadCount(held = 0, sparesAvailable = 0), "no spares")
}

fun main() {
    val tests: List<Pair<String, () -> Unit>> = listOf(
        "pedroMapping" to ::pedroMapping,
        "collectsWhenIntakeInAndRampDown" to ::collectsWhenIntakeInAndRampDown,
        "noCollectWhenIntakeReversedOrStopped" to ::noCollectWhenIntakeReversedOrStopped,
        "noCollectWhenRampUp" to ::noCollectWhenRampUp,
        "noCollectWhenFull" to ::noCollectWhenFull,
        "flyingBallNotCollectable" to ::flyingBallNotCollectable,
        "launchesOnRelease" to ::launchesOnRelease,
        "noLaunchWhenArmNotWound" to ::noLaunchWhenArmNotWound,
        "noLaunchWithoutTransition" to ::noLaunchWithoutTransition,
        "backwardLaunchFacingUp" to ::backwardLaunchFacingUp,
        "backwardLaunchFacingRight" to ::backwardLaunchFacingRight,
        "flightTime" to ::flightTime,
        "landingOutsideFieldIsOutOfPlay" to ::landingOutsideFieldIsOutOfPlay,
        "preloadRespectsCapacity" to ::preloadRespectsCapacity,
    )
    var failed = 0
    for ((name, test) in tests) {
        try {
            test()
            println("PASS $name")
        } catch (e: AssertionError) {
            println("FAIL $name: ${e.message}")
            failed++
        }
    }
    println(if (failed == 0) "All ${tests.size} tests passed" else "$failed of ${tests.size} tests FAILED")
    if (failed > 0) kotlin.system.exitProcess(1)
}
