#!/usr/bin/env bash
# Unit tests for the Raybot ball logic (pure Kotlin, no simulator needed).
# Compiles RaybotBallLogic.kt + the test with kotlinc, then runs the test's main().
# Exits non-zero if compilation fails or any test fails.
set -euo pipefail
cd "$(dirname "$0")"

KOTLINC=.deps/kotlinc
OUT=out_test
CP="$KOTLINC/lib/kotlin-stdlib.jar:$KOTLINC/lib/kotlin-test.jar"

rm -rf "$OUT" && mkdir -p "$OUT"
"$KOTLINC/bin/kotlinc" \
  Controller/src/virtual_robot/robots/classes/RaybotBallLogic.kt \
  test/raybot/RaybotBallLogicTest.kt \
  -cp "$CP" -d "$OUT" -jvm-target 17 -nowarn
java -cp "$OUT:$CP" virtual_robot.robots.classes.RaybotBallLogicTestKt
