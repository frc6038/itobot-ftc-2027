#!/usr/bin/env bash
set -euo pipefail

SERVO_REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SERVO_GRADLE_CACHE="${GRADLE_USER_HOME:-$HOME/.gradle}"
SERVO_JUNIT_JAR="$(find "$SERVO_GRADLE_CACHE/caches/modules-2/files-2.1/junit/junit/4.13.2" -name 'junit-4.13.2.jar' -print -quit)"
SERVO_HAMCREST_JAR="$(find "$SERVO_GRADLE_CACHE/caches/modules-2/files-2.1/org.hamcrest/hamcrest-core/1.3" -name 'hamcrest-core-1.3.jar' -print -quit)"
SERVO_CLASSES="$SERVO_REPO_ROOT/TeamCode/build/intermediates/javac/debug/compileDebugJavaWithJavac/classes"
SERVO_ROBOTCORE_AAR="$(find "$SERVO_GRADLE_CACHE/caches/modules-2/files-2.1/org.firstinspires.ftc/RobotCore/12.0.0" -name '*.aar' -print -quit)"
SERVO_TEST_CLASSES="$SERVO_REPO_ROOT/build/servo-lift-isolated-tests"

if [[ ! -f "$SERVO_JUNIT_JAR" || ! -f "$SERVO_HAMCREST_JAR" || ! -f "$SERVO_ROBOTCORE_AAR" ]]; then
    printf 'JUnit 4.13.2, Hamcrest 1.3, or RobotCore 12.0 AAR not found in Gradle cache\n' >&2
    exit 1
fi

cd "$SERVO_REPO_ROOT"
./gradlew :TeamCode:compileDebugJavaWithJavac --offline --quiet
mkdir -p "$SERVO_TEST_CLASSES"
unzip -p "$SERVO_ROBOTCORE_AAR" classes.jar > "$SERVO_TEST_CLASSES/robotcore.jar"
SERVO_TEST_CP="$SERVO_TEST_CLASSES:$SERVO_CLASSES:$SERVO_TEST_CLASSES/robotcore.jar:$SERVO_JUNIT_JAR:$SERVO_HAMCREST_JAR"
javac -cp "$SERVO_TEST_CP" \
    -d "$SERVO_TEST_CLASSES" \
    TeamCode/src/test/java/org/firstinspires/ftc/teamcode/mechanisms/lift/DualServoLiftTest.java \
    TeamCode/src/test/java/org/firstinspires/ftc/teamcode/opmode/TeleOpProfileTest.java
java -cp "$SERVO_TEST_CP" \
    org.junit.runner.JUnitCore \
    org.firstinspires.ftc.teamcode.mechanisms.lift.DualServoLiftTest \
    org.firstinspires.ftc.teamcode.opmode.TeleOpProfileTest
