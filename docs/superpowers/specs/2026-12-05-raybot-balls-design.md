# Raybot balls: collect and launch game pieces in virtual_robot

Date: 2026-12-05 · Branch: `raybot-sim` (fork: flackery/virtual_robot) · Status: approved

## Intent

The Raybot simulated robot (`RaybotSim.kt`) runs the Raybotics team's real OpModes, but its intake
and catapult only exist as numbers: nothing is collected and nothing flies. Add balls the robot can
pick up with its intake and throw with its catapult, so the team can *see* whether an auto
(e.g. AutoZephyr: preload shot → collect at a "flower" → shot → collect → shot) actually collects
and launches at the right moments. Also a showcase for Kotlin (new sim code is Kotlin).

## Goals

- Balls are physical objects on the field: the robot pushes them, they bounce off walls.
- The intake collects a ball it touches, only while the team's code runs the intake inward and the
  ramp is deployed, up to a capacity.
- When the catapult fires (clutch released while the arm is wound down), every held ball is thrown,
  flies a set distance, lands and rolls to a stop.
- The number of held balls is visible on the robot.
- Unknown real-game facts are settings in one place, easy for the team to correct.

## Non-goals

- Goals, scoring, the real BioBuzz field elements (only the field picture + outer walls).
- Drawing the catapult arm or ramp.
- Any change to the team's repo; the team's code runs unchanged.

## Anti-goals

- Balls passing through the robot or walls while on the ground (would make it look broken).
- Catapult throwing when the arm isn't wound (the team's TeleOp releases the clutch at INIT).

## Approaches considered

1. **Use virtual_robot's game-element framework (chosen).** New `Game` + `Ball` game element with a
   dyn4j body, like Ultimate Goal's `Ring` + `UltiBot`. Real collisions; more work.
2. Draw balls inside `RaybotSim` only (no physics). Faster, but balls pass through things.
3. Real BioBuzz field with goals/scoring. Needs game-manual geometry; out of scope.

Mark picked the recommended approach (1) on 2026-12-05.

## Design

- **`RaybotBioBuzz` game** (Kotlin, `virtual_robot.games`). `Config.GAME` switches from `NoGame` to it.
  `resetGameElements()` puts balls at the configured start spots; the rest stay off-field as spares.
- **`Ball` game element** (Kotlin, `virtual_robot.game_elements.classes`, `ball.fxml`), modeled on
  `Ring`: statuses ON_FIELD (normal physics, collides), FLYING (collides with nothing, no damping),
  HELD (out of the physics world, carried by the robot), OFF_FIELD (spare/out of play). Status changes
  requested during collision callbacks are applied after the world step (same rule as `Ring`).
- **Intake** on `RaybotSim`: a sensor fixture across the front of the chassis. A touching ON_FIELD ball
  is collected when `intakeMotor` velocity is inward (positive, as the team's code commands it) above a
  threshold, the ramp servo is deployed (if required by settings), and held < capacity.
- **Launch**: on the clutch's engaged→released transition, if the arm was wound (catapult model's
  armTicks at the bottom), all held balls are released at the back (or front) of the robot with a speed
  along the robot's heading; each flies `distance` inches, then becomes ON_FIELD with reduced speed and
  rolls to a stop. A ball landing outside the field goes OFF_FIELD.
- **Preload / reset**: implement virtual_robot's `ControlsElements` so the existing "Preload" button
  (before INIT) loads `preload` spares onto the robot and "Reset game elements" clears held balls and
  re-places field balls.
- **Display**: a held-ball count drawn on the robot (in `raybot.fxml`).
- **Settings** (one Kotlin object, top of `RaybotSim.kt`): ball diameter (5 in), capacity (3), preload
  count (1), launch direction (BACKWARD; the team's shot poses face a wall), launch distance (60 in),
  ramp-required (true), start spots (3 balls at each flower: Pedro (126, 95) and (96, 13)).
  Pedro coordinates are used for start spots so they match the team's code.

## Left to the builder

Exact fixture sizes/offsets, flight speed, roll-out speed/damping, ball colour, ball pool size, and how
the held count is drawn: pick sensible values and note them in code comments.
