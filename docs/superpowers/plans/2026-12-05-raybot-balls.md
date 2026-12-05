# Raybot Balls Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Balls on the field that RaybotSim collects with its intake and throws with its catapult.

**Architecture:** Decision logic (when to collect, when to launch, launch velocity, coordinate mapping) is pure Kotlin in one file with unit tests. A `Ball` game element and `RaybotBioBuzz` game reuse virtual_robot's game-element framework (dyn4j bodies, `Ring`/`UltimateGoal` pattern). `RaybotSim` gets an intake sensor fixture, launch handling and `ControlsElements` (Preload/Reset buttons).

**Tech Stack:** Kotlin 2.5.0 (`.deps/kotlinc`), Java 17, JavaFX 17, dyn4j 4.1.4, kotlin-test (assertions only, no JUnit runner).

**Spec:** `docs/superpowers/specs/2026-12-05-raybot-balls-design.md`

## Global Constraints

- All new code is Kotlin; Java files change only where Java must reference new classes (`Config.java`).
- No changes to the team's repo or to `raybotics_sim_overrides/`.
- Settings defaults: ball diameter 5 in, capacity 3, preload 1, launch direction BACKWARD, launch distance 60 in, ramp required true, start spots 3 balls at each of Pedro (126, 95) and (96, 13).
- Start spots are Pedro coordinates (0–144, corner origin); sim inches = Pedro − 72 (existing `placeAt` mapping).
- Team hardware facts (from `RaybotRatchet.java`): intake "in" = `intakeMotor` velocity +700 (user frame; `DcMotorExImpl.getVelocity()` is user-frame); ramp deployed = `rampServo` 0.69420, retracted 0.0; clutch engaged 0.05, released 0.2.
- Status changes requested inside dyn4j collision callbacks are applied after the world step (never add/remove bodies during the step).
- Build: `./run.sh` (local, kotlinc then javac). Tests: `./test_raybot.sh`.

## Review Focus

- Clutch released while arm is up (team TeleOp does this at INIT) → nothing launches. Test: `noLaunchWhenArmNotWound` (Task 1).
- Intake reversed (team `reverseIntake()`, velocity −700) or stopped → nothing collected. Test: `noCollectWhenIntakeReversedOrStopped` (Task 1).
- Ball thrown toward/over a wall → lands OFF_FIELD instead of stuck in or beyond the wall. Test: `landingOutsideFieldIsOutOfPlay` (Task 1).
- Just-launched ball touching the intake → not re-collected while FLYING. Test: `flyingBallNotCollectable` (Task 1); Task 3 must pass ball status into `shouldCollect`.
- Reset/Preload pressed repeatedly → no ball both held and on the field; held count never exceeds capacity. Test: `preloadRespectsCapacity` (Task 1); Task 3 manual check step.

---

### Task 1: Settings and ball logic (pure Kotlin, tested)

**Files:**
- Create: `Controller/src/virtual_robot/robots/classes/RaybotBallLogic.kt`
- Create: `test/raybot/RaybotBallLogicTest.kt`
- Create: `test_raybot.sh` (compiles logic + test with kotlinc, runs `RaybotBallLogicTestKt`, exits non-zero on failure)

**Interfaces:**
- Produces (package `virtual_robot.robots.classes`):
  - `enum class LaunchDirection { FORWARD, BACKWARD }`
  - `enum class BallStatus { ON_FIELD, FLYING, HELD, OFF_FIELD }`
  - `object RaybotSimSettings { var ballDiameterInches = 5.0; var capacity = 3; var preload = 1; var launchDirection = LaunchDirection.BACKWARD; var launchDistanceInches = 60.0; var launchSpeedInchesPerSec = 120.0; var rampRequired = true; var intakeOnThreshold = 300.0; var rampDeployedAbove = 0.35; val startSpotsPedro: List<Pair<Double, Double>> }` (6 spots: three around (126, 95), three around (96, 13), ~6 in apart so they don't overlap)
  - `fun pedroToSimInches(xPedro: Double, yPedro: Double): Pair<Double, Double>`
  - `fun shouldCollect(ballStatus: BallStatus, intakeVelocity: Double, rampPosition: Double, held: Int, s: RaybotSimSettings = RaybotSimSettings): Boolean`
  - `fun shouldLaunch(wasEngaged: Boolean, isEngaged: Boolean, armWound: Boolean): Boolean`
  - `fun launchVelocityInchesPerSec(robotHeadingRadians: Double, s: RaybotSimSettings = RaybotSimSettings): Pair<Double, Double>` (sim frame: heading 0 = facing +y; BACKWARD = opposite of facing)
  - `fun flightTimeMs(s: RaybotSimSettings = RaybotSimSettings): Double`
  - `fun isOutsideField(xInches: Double, yInches: Double, ballRadiusInches: Double): Boolean` (sim inches, field ±72)
  - `fun preloadCount(held: Int, sparesAvailable: Int, s: RaybotSimSettings = RaybotSimSettings): Int`

- [ ] **Step 1: Write the failing tests** in `test/raybot/RaybotBallLogicTest.kt`, a `fun main()` calling each test and printing `PASS <name>`:
  - `pedroMapping`: `pedroToSimInches(85.1, 131.8)` == (13.1, 59.8) ±1e-9
  - `collectsWhenIntakeInAndRampDown`: `shouldCollect(ON_FIELD, 700.0, 0.6942, 0)` is true
  - `noCollectWhenIntakeReversedOrStopped`: −700.0 and 0.0 → false
  - `noCollectWhenRampUp`: ramp 0.0 → false; with `rampRequired=false` → true (restore setting after)
  - `noCollectWhenFull`: held 3 → false
  - `flyingBallNotCollectable`: FLYING, HELD, OFF_FIELD → false
  - `launchesOnRelease`: `shouldLaunch(true, false, true)` true
  - `noLaunchWhenArmNotWound`: `shouldLaunch(true, false, false)` false
  - `noLaunchWithoutTransition`: (false,false,true) and (true,true,true) false
  - `backwardLaunchFacingUp`: heading 0 → (0, −120) ±1e-9; FORWARD → (0, 120)
  - `backwardLaunchFacingRight`: heading −π/2 (facing +x) → (−120, 0)
  - `flightTime`: 60 in at 120 in/s → 500.0 ms
  - `landingOutsideFieldIsOutOfPlay`: (0,0)→false; (71,0) r=2.5 → true; (0,−80) → true
  - `preloadRespectsCapacity`: held 0, spares 10 → 1; held 3 → 0; held 2 with preload=3 → 1; spares 0 → 0

- [ ] **Step 2: Run `./test_raybot.sh`** — Expected: compile error (functions not defined).

- [ ] **Step 3: Implement `RaybotBallLogic.kt`** with the signatures above. Collect only when status is ON_FIELD, velocity > threshold, (ramp > rampDeployedAbove or !rampRequired), held < capacity. Launch = `wasEngaged && !isEngaged && armWound`. Out-of-field when `abs(x) > 72 - r || abs(y) > 72 - r`. Short KDoc on the settings object explaining each value and that the team should correct them.

- [ ] **Step 4: Run `./test_raybot.sh`** — Expected: all `PASS`, exit 0.

- [ ] **Step 5: Commit**
```bash
git add Controller/src/virtual_robot/robots/classes/RaybotBallLogic.kt test/raybot test_raybot.sh
git commit -m "Add Raybot ball settings and logic with tests"
```

### Task 2: Ball game element and RaybotBioBuzz game

**Files:**
- Create: `Controller/src/virtual_robot/game_elements/classes/Ball.kt`
- Create: `Controller/src/virtual_robot/game_elements/fxml/ball.fxml` (one `Circle fx:id="ballCircle"`, radius 10.4 = 2.5 in at 600-px field scale, yellow `#f2c200`, fx:controller `virtual_robot.game_elements.classes.Ball`)
- Create: `Controller/src/virtual_robot/games/RaybotBioBuzz.kt`
- Modify: `Controller/src/virtual_robot/config/Config.java:51` (`GAME = new virtual_robot.games.RaybotBioBuzz()`)

**Interfaces:**
- Consumes: `BallStatus`, `RaybotSimSettings`, `pedroToSimInches`, `isOutsideField`, `flightTimeMs` (Task 1).
- Produces:
  - `@GameElementConfig(name = "Ball", filename = "ball", forGame = RaybotBioBuzz::class, numInstances = 20) class Ball : VirtualGameElement()`
    - `companion object { val balls: MutableList<Ball>; fun spares(): List<Ball> }` (spares = OFF_FIELD balls)
    - `val status: BallStatus`; `fun setStatus(s: BallStatus)` (not from collision callbacks); `fun requestStatus(s: BallStatus)` (safe from callbacks, applied in `updateState`)
    - `fun launch(xInches: Double, yInches: Double, vxInPerSec: Double, vyInPerSec: Double)` → FLYING at that spot/velocity; after `flightTimeMs()` becomes ON_FIELD with velocity × 0.3, or OFF_FIELD if `isOutsideField`.
    - Body: circle of `ballDiameterInches` (scale the fxml circle to the setting before building the body). ON_FIELD: normal filter, linear damping ~3 (rolls to a stop). FLYING: collides with nothing, damping 0. HELD/OFF_FIELD: out of world and display (`setOnField(false)`).
  - `class RaybotBioBuzz : Game()`: `initialize()` registers Balls into `Ball.balls`; `resetGameElements()` sets all OFF_FIELD then places one ball per `startSpotsPedro` spot ON_FIELD; no human player (`hasHumanPlayer()` false, other human-player methods no-ops).

- [ ] **Step 1: Implement `Ball.kt`, `ball.fxml`, `RaybotBioBuzz.kt`; switch `Config.GAME`.** Follow `Ring.java` / `UltimateGoal.java` for body setup (`Dyn4jUtil.createBody`, `FixtureData`), filters (own category bit distinct from Ring's) and the status/nextStatus pattern.

- [ ] **Step 2: Build** — Run: `./run.sh` — Expected: window opens, no exceptions in output.

- [ ] **Step 3: Check on screen (Mark)** — Expected: 6 yellow balls near the two flower spots (upper right, lower middle). Driving Raybot (e.g. greatTeleop with the virtual gamepad) into them pushes them; they stop at walls. "Reset game elements" (before INIT) puts them back.

- [ ] **Step 4: Run `./test_raybot.sh`** — Expected: still all PASS.

- [ ] **Step 5: Commit**
```bash
git add Controller/src/virtual_robot/game_elements Controller/src/virtual_robot/games/RaybotBioBuzz.kt Controller/src/virtual_robot/config/Config.java
git commit -m "Add Ball game element and RaybotBioBuzz game"
```

### Task 3: Intake, launch, preload and held count on RaybotSim

**Files:**
- Modify: `Controller/src/virtual_robot/robots/classes/RaybotSim.kt`
- Modify: `Controller/src/virtual_robot/robots/fxml/raybot.fxml` (add `Text fx:id="heldText"` centered on the chassis, bold, white with black stroke)

**Interfaces:**
- Consumes: Task 1 functions/settings; `Ball` API and `Ball.spares()` (Task 2).
- Produces: `RaybotSim` implements `virtual_robot.robots.ControlsElements` (`preloadElements(game)`, `clearLoadedElements(game)`), both no-ops unless `game is RaybotBioBuzz`.

- [ ] **Step 1: Intake.** In `initialize()`: add a sensor `BodyFixture` to `chassisBody`, 14 × 4 in, at the front edge (+7 in on the robot's local forward axis, matching `MecDynamicBot`'s orientation), plus a world collision listener (pattern: `UltiBot.handleNarrowPhaseCollisions`). When the other body's user data is a `Ball` and `shouldCollect(ball.status, intakeMotor.velocity, rampServo.internalPosition, held.size)` → remember it as `ballToLoad` and return false; in `updateStateAndSensors` (after `super`) move it to HELD and into `held`.

- [ ] **Step 2: Launch.** In `updateStateAndSensors`, keep `wasEngaged` across frames; armWound = `armTicks >= CATAPULT_TRAVEL_TICKS` *before* this frame's release resets it. If `shouldLaunch(...)`, launch every held ball from 9 in behind (BACKWARD) or ahead (FORWARD) of center with `launchVelocityInchesPerSec(headingRadians)`, spread sideways ±3 in so they don't overlap, then clear `held`.

- [ ] **Step 3: Preload/clear.** `preloadElements`: take `preloadCount(held.size, Ball.spares().size)` spares → HELD. `clearLoadedElements`: held balls → OFF_FIELD, clear list and `ballToLoad`.

- [ ] **Step 4: Held count.** `updateDisplay()` sets `heldText` to the count (hidden when 0).

- [ ] **Step 5: Build and test** — Run: `./test_raybot.sh && ./run.sh` — Expected: tests PASS; window opens without exceptions.

- [ ] **Step 6: Check on screen (Mark)** with AutoZephyr: Reset → Preload (robot shows 1) → INIT → START. Expected: first shot throws 1 ball backward ~60 in; at each flower the robot collects (count rises to max 3); each later shot empties it. Then press Reset and Preload twice: count is 1 (not 2 with preload 1); no ball is both on the field and counted.

- [ ] **Step 7: Commit and push**
```bash
git add Controller/src/virtual_robot/robots/classes/RaybotSim.kt Controller/src/virtual_robot/robots/fxml/raybot.fxml
git commit -m "Raybot collects balls with its intake and throws them with the catapult"
git push
```
