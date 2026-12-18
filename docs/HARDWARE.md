# Hardware and calibration

## TeleOp horizontal aim (first version)

- Configure an upright USB webcam named `Webcam 1`, pointing in the launch direction.
- With INIT active, use gamepad 1 D-pad left for RED or right for BLUE, before START.
  No alliance is selected by default; aim cannot turn until an alliance is selected.
- Hold LB to replace only rotation with camera bearing correction. Translation stays manual
  and robot-centric. Release LB or move the right stick horizontally to resume manual turning.
- Only the selected alliance's SCORING/AUDIENCE clusters with finite roll inside (-90, 90)
  are eligible. This follows FIRST's upright-camera scoring-cell heuristic; it is not proof
  of an unobstructed shot. If multiple eligible clusters are visible, choose the smallest
  absolute bearing. The initial version has no automatic search or autonomous translation.
- Missing/stale targets command zero automatic turn. The 100 ms limit uses the original
  frame acquisition time, not the time the result was read. A missing camera leaves manual
  driving available; the Driver Station reports the initialization error.
- Initial gain 2.5/radian, minimum turn 0.22, maximum turn 0.60, tolerance 2.5 degrees. Adjust
  `RobotConfig.Vision` after checking bearing sign and camera/shooter alignment on the robot.
  TeleOp retains its provisional zero offset. Autonomous requires a separate measured offset.
- Aim does not trigger feeder or judge shooter readiness. Manual RT requests are interlocked by both shooter velocities.

References: [FIRST AprilTag cluster targeting](https://ftc-docs.firstinspires.org/en/latest/tech_tips/tech-tips/tech-tip-apriltag-clusters/tech-tip-apriltag-clusters.html),
[BIOBUZZ TU12 manual](https://ftc-resources.firstinspires.org/ftc/game/manual?fid=71b3f40c-229b-4af1-a51a-08adafb29597).

Hardware names and provisional defaults are in `RobotConfig`. Configure matching names in the Robot Controller: `frontLeft`, `frontRight`, `rearLeft`, `rearRight`, `imu`, and `Webcam 1`; the two optional ToF names are `frontLeftTof` and `frontRightTof`.

Before first drivetrain operation:

1. Put the robot on blocks and run **ITOBOT Diag: Drive Motor Direction**. Confirm and, if needed, change only the four motor directions in `RobotConfig.Drive`.
2. Run **Drive Bring-Up** at its capped power and verify forward, strafe, and rotation.
3. Set the actual Control Hub logo/USB orientation in `RobotConfig.Imu`, then validate positive CCW heading in **IMU**.
4. Only for optional OTOS diagnostics, measure OTOS center offset, calibrate angular then linear scalar, and put values in `RobotConfig.Otos`. Check the result with **OTOS**.
5. Set the camera position in its FTC configuration; use **Vision** to validate target range/bearing/yaw. Vision does not localize from BIOBUZZ tags.
6. Measure conservative stop/slowdown distances if ToF sensors are installed before enabling `CollisionGuard` in a competition subsystem.

Motor model, gear ratio, wheel diameter, OTOS offset/scalars, hub orientation, camera mounting, ToF presence, and control tuning are intentionally calibration items, not assumptions in core logic.

## Dual-hub motor mapping

| Module | Motor port | Hardware name |
|---|---:|---|
| Control Hub | 0 | rearLeft |
| Control Hub | 1 | frontLeft |
| Control Hub | 2 | frontRight |
| Control Hub | 3 | rearRight |
| Expansion Hub | 0 | intake |
| Expansion Hub | 1 | shooterLeft |
| Expansion Hub | 2 | shooterRight |
| Expansion Hub | 3 | feeder |

Connect the Expansion Hub using RS485 and XT30 power
with the robot powered off.

Drive uses RUN_WITHOUT_ENCODER. Position reads remain available if wired. Left drive motors use FORWARD and right motors REVERSE.

## Intake mechanism

- Hardware name: intake
- Run mode: RUN_WITHOUT_ENCODER
- Initial direction: FORWARD (requires physical validation)
- Intake power 1.0, outtake magnitude 0.25
- Gamepad 1 LT: intake
- Gamepad 1 RT requests intake and readiness-gated feeder
- Both triggers or neither: stop
- Diagnostic: ITOBOT Diag: Intake
- Configuration: RobotConfig.Intake

Disable RobotConfig.Intake.ENABLED for drivetrain-only
operation when the intake hardware is not installed.

Validate motor direction and mechanical clearance before
increasing the configured power.

## Dual positional lift

In Driver Station Robot Configuration choose the standard positional **Servo**
type for both devices. Remove the previous continuous rotation entries, save
and activate. Compare the SDK controller connections in telemetry to the table.

| Hub | Servo port | Name | SDK direction |
|---|---|---|---|
| Control Hub | 0 | `flowerLiftLeft` | FORWARD |
| Expansion Hub | 0 | `flowerLiftRight` | REVERSE |

### Direct lift controls in Main and Test TeleOp

Both profiles use the same 500–2500 µs mapping and direct paired commands.
Release gamepad 1 X and Y if held at START.
X commands both servos directly to `TEST_UP=1.0` (nominal 180°), Y to
`TEST_DOWN=0.0` (nominal 0°). Both or neither retain the last target.
The SDK reverses the right output. INIT and START send no position.
Holding PWM may exert torque. A fault may disable PWM and release a load.

The operator confirmed both endpoints and full travel in both directions with
the linkages installed under competition load. Main TeleOp requires
`COMPETITION_ENABLED=true`, `ASSEMBLED_TRAVEL_VERIFIED=true` and
`DISCONNECTED_BENCH_TEST=false`. These settings apply to the tested assembly.
Clear travel verification and recheck after changing the linkage, load,
directions or endpoints. Disconnected bench mode enables only the Test TeleOp
lift among the two driving profiles. Shooter and feeder stay disabled in Test
TeleOp. Main starts validated velocity targets at START and requires RT and readiness to feed.

### Unloaded calibration

1. Disconnect both mechanical linkages and support the mechanism independently.
   Check both labels and order variants against the exact data sheet. Confirm
   positional DS3230 180° operation, 500–2500 µs travel, 1500 µs center and
   a suitable supply for both servos including stall current. A [180° product
   listing](https://evelta.com/ds3230-6v-30kg-cm-180deg-1-397-rc-digital-servo-motor-waterproof-ip66/)
   cannot identify the units mounted on the robot. Leave the mode locked if uncertain.
2. In INIT release A and B, then press both to confirm the above checks for this
   session. Release the controls and press START. INIT and START issue no position
   command. With no confirmation, restart INIT to unlock. The first L3 command
   on each side sets and checks its PWM range, then requests 90°. This can move
   the shaft immediately. SDK scaling is 0–1. Direction is applied once by the SDK.
3. RB cycles LEFT, RIGHT, BOTH. Start each individual side with L3. Hold X/Y
   to increase/decrease the command at 30 degrees/s or 5 degrees/s with LB.
   Each D-pad press adds/subtracts 5° (up/down) or 1° (right/left). Release
   or hold both X and Y to retain the target. Commands clamp to 0–180°.
4. Verify each physical direction before recording. Change LEFT_REVERSED or
   RIGHT_REVERSED in RobotConfig.Lift if necessary and start a new session.
   With adjustment buttons released, wait for the shaft to settle. A records
   UP and B records DOWN for the selected individual servo. Use distinct
   values per side. R3 toggles normalized values alongside the angles. Copy
   all four values before STOP. Records live in RAM only.
5. End each individual calibration at the same named endpoint, e.g. DOWN.
   BOTH requires all four confirmations. Positive changes advance toward UP,
   negative toward DOWN. The longer arc sets the step, and both commands use
   DOWN + progress × (UP − DOWN). L3 explicitly centers both at 90°.
   If the centers have different normalized progress, individually return to
   matching endpoints and record them again before paired adjustment.
   Keep both linkages disconnected throughout this test.

Telemetry reports logical angle, normalized command, nominal pulse after SDK
direction reversal and PWM status. There is no shaft feedback. STOP sends no
new position. Retained PWM can exert holding torque. A detected output fault
blocks further commands and attempts to disable both PWM outputs. Disabling
PWM can release a load. Never transfer unloaded endpoints to an assembled
mechanism without verifying its clearance, travel and load retention.

Build artifact installation, when testing is authorized:

```bash
adb install -r /home/dunya/src/robotics/itobot-ftc-2027-servo/TeamCode/build/outputs/apk/debug/TeamCode-debug.apk
```

## Competition acceptance

No competition measurements were supplied. Keep the approval flags false until the corresponding evidence is recorded. Record robot revision, SDK motor types, hub firmware, battery at rest and under load, date, operator, measurements and pass/fail per run. Repeat after mechanical or configuration changes. Use a clear test area, secured chassis for wheel tests and a safe backstop for loaded trials. Verify STOP between steps. Never work on energized mechanisms.

### 1. Wiring and baseline

Check both hub tables above with power off. Verify each encoder belongs to its motor. Expansion directions in port order are FORWARD, FORWARD, REVERSE, REVERSE. Use Test TeleOp to check X/Y, simultaneous buttons, LT/RT, A/B and bumpers. Check for zero shooter and feeder output. Manually establish safe lift starting clearance before every autonomous run. Neither INIT nor STOP sets a servo position.

### 2. Shooter reference and promotion

1. Empty the mechanism and charge the pack. In **ITOBOT: Shooter RPM Tuning**, START with controls released. Intake and feeder remain zero. Hold both bumpers and X for a 0.15 power pulse (500 ms nominal). Confirm both physical directions, increasing SDK counts and positive ticks/s. Resolve reversed, crossed or missing channels before continuing. Release all controls between runs.
2. Hold both bumpers and A. Record starting and running V, motor types, directions and native PIDF. This uses the existing 0.95 power in RUN_WITHOUT_ENCODER. Allow 1.5 s spin-up. The candidate is the separate left/right mean over at least 1.5 s and ten samples. Each peak-to-peak spread must stay within 6% of its minimum. Copy the displayed means and spreads. Repeat with fresh packs. Release, B or the 10 s limit ends a run. A fault may require a new OpMode session.
3. Keep `RobotConfig.Shooter.VALIDATED=false`. Enter candidate `LEFT_TPS` and `RIGHT_TPS` manually and rebuild. One-argument setVelocity uses ticks/s. With verified counts C per motor revolution, reduction G motor revs per output rev and ratio R output revs per flywheel rev, motor RPM = 60 × ticks/s / C, output RPM = motor RPM / G, flywheel RPM = output RPM / R. Use SpeedGate.ticksPerSecond for the inverse. If C already counts a gearbox output revolution, omit that reduction. Never infer C or R from measured speed.
4. Repeat X then hold both bumpers and Y. Measure time to 90% of reference from live readings, ready time, peak overshoot, mean signed error, spread and voltage sag at full and lower operating charge. Reduce each target only as needed to leave regulation headroom. Reject an unreachable reference. Start with both PIDF arrays null. Record controller defaults before changing one motor and one coefficient per trial. Compare sustained error and ringing. Reject overshoot, unstable gains or prolonged saturation. Avoid additional voltage scaling or external integral control.
5. After accepting unloaded results, explicitly enable VALIDATED on a controlled test build. Use Main TeleOp with legal test loads. START spins continuously. Pulse RT and record velocity dip, last recovery ms, actual shot range and grouping at both charge levels. LT never requests feed. Check interruption and renewed settling after a dip. Clear approval if loaded results fail. Promote only the recorded sustainable pair. Nominal gates are 3% for 200 ms, dropout above 5%, 500 ms response watchdog, 4 s tracking timeout and 15% overspeed trip. These are trial thresholds. Low voltage can exhaust available torque. A tracking fault latches off until restart.

### 3. Drive and IMU

Use **ITOBOT: Drive Encoder Diagnostic** on blocks. Release controls then hold both bumpers with X/Y/A/B for FL/FR/RL/RR respectively. Each 0.15 pulse ends on release or after 700 ms. Check all four channels for positive selected delta, correct wheel rotation, velocity and no crossed channels. Inspect zero or negative responses. Never pulse an unloaded wheel to calibrate floor travel.

On the floor, record counts per motor revolution, all reductions and loaded wheel diameter. Start with π × diameter in metres divided by counts per wheel revolution. Push along measured straight lines both ways. In FL, FR, RL, RR order use the mean count delta for forward and (+ − − +) signed mean for right. Divide the measured distances by the respective count changes for forwardMetersPerTick and lateralMetersPerTick. Repeat and check independent return-to-origin, square, diagonal and rotation runs. Verify CCW yaw and wrap, hub orientation and no false translation on turns. Bound maxTicksPerSecond from real speed including sampling margin. A slipping wheel can still report valid ticks.

Select the profile in auto/Calibration.java. For DRIVE_ENCODER_IMU_VISION set encodersVerified after these checks. Measure massKg, forwardIps and lateralIps, and signed negative forwardDecel and lateralDecel in inches/s² on zero command with the configured BRAKE behavior. Log velocity versus time. Begin with low pathPower. Tune translation, heading and drive separately in Calibration.follower(), then braking, endpoint and connection envelopes. See [Pedro localization](https://pedropathing.com/docs/pathing/tuning/localization) and [versioned sources](https://repo.maven.apache.org/maven2/com/pedropathing/core/2.1.2/). The 2.1.2 drive encoder implementation in the FTC artifact lacks IMU fusion. This project uses only Core, the existing REV outputs and a sampled encoder/IMU adapter.

For IMU_VISION_TIMED, measure each body-frame right/forward demand and duration with the exact IMU turn law, payload and battery range. Populate the timed map in a Calibration constructor with `timed.put(stage, new Leg(right, forward, durationMs))` for each used path and local translation. FACE uses only yaw. Verify LEFT, RIGHT and CENTER separately. Approve only repeatable sequences via timedVerified. Translation is open loop. Neither XY arrival nor actual clearance is observable. Reject the profile if drift or battery variation can violate clearance or parking. No automatic switch after a fault.

### 4. Stationary shooting

Verify upright camera and correct RED SCORING/AUDIENCE selection, including roll, moving HIVE, occlusion and a visible BLUE distractor. Measure bearing at the successful shooter center, range limits in metres and cumulative permitted feed time with four preloads. Set aimOffsetRad, minRangeMeters, maxRangeMeters, feedMs and aimVerified. Update the TeleOp offset separately from the same measured mounting. **Auto Preload** requires manual positioning and alignment. It never turns. Check that three or more distinct fresh frames spanning at least 150 ms are required. Loss of speed, range, alignment or freshness must cut feed. Test reacquisition. No sensor counts individual POLLEN.

### 5. RED corridor, FLOWER and parking

Route.RED stores the following reference in inches and degrees. Heading interpolates independently along each path. The control points are XY only.

| End | X | Y | Heading | Reference from previous |
|---|---:|---:|---:|---|
| START |57.0443|7.7911|90|manual placement|
| P1 |57.2531|28.8989|89.4331|line|
| P2 |21.8777|46.105|124.0065|quadratic via (37.5709, 22.8446)|
| P3 |16.0297|46.0005|-178.9768|line|
| P4 |26.8902|111.1114|87.1579|quadratic via (25.1434, 75.9254)|
| P5 |56.3911|123.9039|23.4429|line|
| P6 |56.6522|108.7096|-89.0156|line|
| P7 |11.8526|106.7255|-177.4641|line|

1. Measure chassis and deployed lift envelopes. Sweep corners and protrusions along the entire corridor, including turns, alignment corrections and worst permitted connections. Check HIVE, FLOWER, obstacles, alliance boundaries, collection rules and full parking footprint against the current field and manual. Reject any route lacking margin for pose error. Never mirror to BLUE.
2. Approve one Path Test leg at a time with testPath and pathTestApproved. Use P1, P2, P4, P5, P6 or PARK. Start at the previous pose except P4 starts at P2 facing 180° and direct P6 starts at P4. Shooter stays off. Record actual endpoint, heading, settling, drift and duration. Set connectionIn and connectionRad from safe entry bounds. The follower releases without HOLD. Subsequent curves start from measured pose.
3. Validate physical capacity even with residual preload before setting capacityLimited. Otherwise use stationary preload only. With linkage clear verify that UP deploys, DOWN retracts and measure loaded deployMs and retractMs including margin. Confirm deployUpVerified. Measure reverse clearance from P3 before retraction, set clearanceIn and exitVerified. Require safe retreat even from a lateral extreme. Time alone cannot prove clearance. Start Flower Maneuver Test at P2 only after flowerTestApproved. First use cycles=0. Check turn to 180° before deployment, intake before approach, no commanded rotation until clear, then safe retraction. Tune approach and strafe at low power. Verify amplitudeIn with localization before allowing up to two cycles within the 3 s collection budget. A fault leaves the lift at its last command. Stop and recover manually.
4. Execution requires candidate A, a reverse departure toward P2 before the P4 curve. The original direct P3 departure remains reference only. Candidate B uses directP6 and skips P5. It shortens the P4–P6 centerline from 47.35 to 29.86 inches. Check the nearly 176° heading change and swept footprint under load. Set directVerified only after separate trials. Neither geometry nor the 13.7 s visualizer estimate establishes clearance or elapsed time.
5. Measure parking time from P6 including permitted vision deviations and margin. Set parkMs and parkingVerified. Set remainingCycleMs for the complete worst-case post-preload sequence including park. Verify both against the 29 s software deadline and stage limits in Mission.Stage. The second feed can be cut short for park. A failed connection stops in place. Test STOP, target loss, low speed, invalid feedback and deadline separately. Only then approve the RED configuration with redCompetitionApproved. Clear all affected approvals after changing the profile, route, hardware or calibration.
