# Architecture

The platform uses pragmatic subsystem ports and adapters. Inputs create a `DriveIntent`; shaping, optional field-centric conversion, heading hold, and explicitly enabled assists modify it; `MecanumDrive` converts it to `WheelSpeeds`; only `DriveIO` writes motors.

`MecanumKinematics` is pure math. `RevMecanumDriveIO` owns motor direction and zero-power configuration, so a motor-polarity fix cannot silently change drivetrain math. `HeadingSource`, `Localizer`, `VisionSystem`, and `DistanceSensorIO` isolate FTC hardware APIs. `RobotState` publishes immutable snapshots for reads instead of becoming a mutable global controller.

Competition samples the four SDK direction-adjusted drive encoders and REV yaw once per loop. `EncoderPose` integrates metres and CCW radians. `PedroBridge` converts to inches for Pedro Core 2.1.2 and converts its field vectors into wheel demands. The same estimator runs during vision and local manoeuvres. A timed diagnostic has no XY estimate. OTOS is isolated to optional diagnostics.

`Mission` selects one owner per stage. `Navigation` produces a candidate output and releases the previous follower at transitions. Only `AutoBase` commits that output through drive IO after checking abort conditions. Moving BIOBUZZ targets provide relative observations only. A path after alignment starts at the measured pose or fails the connection check.

`ShooterSubsystem` owns the coupled shaft. Both motors use `RUN_WITHOUT_ENCODER` and receive the same normalized command from one voltage-compensated PI controller. Only the right encoder provides position and velocity. `SpeedGate` checks feedback, settling, overspeed and recovery. Shaft speed alone cannot verify individual torque. Separate unloaded pulses in `Shooter RPM Tuning` test each motor with the other coasting. Only the diagnostic can command open-loop pulses and baseline power.

`ShotLock` checks the CELL, frame sequence, bearing, range and settling. Autonomous and Main LB + RT require both gates. Manual RT bypasses only the vision check. The shooter subsystem enforces channel, speed, freshness and fault checks before feeding. Test TeleOp never enables either output. See [physical acceptance](HARDWARE.md#competition-acceptance).
