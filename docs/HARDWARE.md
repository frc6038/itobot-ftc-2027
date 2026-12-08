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
- Initial gain 0.8/radian, maximum turn 0.25, tolerance 1.5 degrees. Adjust
  `RobotConfig.Vision` after checking bearing sign and camera/shooter alignment on the robot.
  The bearing offset starts at zero and assumes the optical axis matches launch direction.
- Aim does not trigger feeder or judge shooter readiness. X/Y/LT mechanism controls remain manual.

References: [FIRST AprilTag cluster targeting](https://ftc-docs.firstinspires.org/en/latest/tech_tips/tech-tips/tech-tip-apriltag-clusters/tech-tip-apriltag-clusters.html),
[BIOBUZZ TU12 manual](https://ftc-resources.firstinspires.org/ftc/game/manual?fid=71b3f40c-229b-4af1-a51a-08adafb29597).

Hardware names and provisional defaults are in `RobotConfig`. Configure matching names in the Robot Controller: `frontLeft`, `frontRight`, `rearLeft`, `rearRight`, `imu`, `otos`, and `Webcam 1`; the two optional ToF names are `frontLeftTof` and `frontRightTof`.

Before first drivetrain operation:

1. Put the robot on blocks and run **ITOBOT Diag: Drive Motor Direction**. Confirm and, if needed, change only the four motor directions in `RobotConfig.Drive`.
2. Run **Drive Bring-Up** at its capped power and verify forward, strafe, and rotation.
3. Set the actual Control Hub logo/USB orientation in `RobotConfig.Imu`, then validate positive CCW heading in **IMU**.
4. Measure OTOS center offset, calibrate angular then linear scalar, and put values in `RobotConfig.Otos`. Check the result with **OTOS**.
5. Set the camera position in its FTC configuration; use **Vision** to validate target range/bearing/yaw. Vision does not localize from BIOBUZZ tags.
6. Measure conservative stop/slowdown distances for the installed ToF sensors before enabling `CollisionGuard` in a competition subsystem.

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

The current drivetrain operates without encoders.

## Intake mechanism

- Hardware name: intake
- Run mode: RUN_WITHOUT_ENCODER
- Initial direction: FORWARD (requires physical validation)
- Forward power: 1.0; reverse power: 0.75
- Gamepad 1 X: intake forward
- Gamepad 1 Y: intake forward and feeder on
- Hold gamepad 1 LT past the 0.10 deadband: intake reverse, feeder off
- Release LT: reverse stops; release all controls: intake and feeder stop
- X + Y or LT + X/Y: intake and feeder stop
- Disabling intake also keeps the feeder stopped
- Diagnostic: ITOBOT Diag: Intake
- Configuration: RobotConfig.Intake

Disable RobotConfig.Intake.ENABLED for drivetrain-only
operation when the intake hardware is not installed.

Validate motor direction and mechanical clearance before
increasing the configured power.
