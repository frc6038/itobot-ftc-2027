# Architecture

The platform uses pragmatic subsystem ports and adapters. Inputs create a `DriveIntent`; shaping, optional field-centric conversion, heading hold, and explicitly enabled assists modify it; `MecanumDrive` converts it to `WheelSpeeds`; only `DriveIO` writes motors.

`MecanumKinematics` is pure math. `RevMecanumDriveIO` owns motor direction and zero-power configuration, so a motor-polarity fix cannot silently change drivetrain math. `HeadingSource`, `Localizer`, `VisionSystem`, and `DistanceSensorIO` isolate FTC hardware APIs. `RobotState` publishes immutable snapshots for reads instead of becoming a mutable global controller.

## Autonomous navigation V2

`AutoDrive` accepts only forward F and clockwise R. Left wheels share F+R and right wheels share F−R, scaled together. Drive IO rejects nonfinite, unpaired or excessive autonomous outputs and stops every motor. TeleOp keeps its mecanum mixer. All four drive motors use open-loop power. The RR encoder is excluded by default. Select the layout before INIT. Drive-only tests clear the REV manual bulk cache per snapshot and restore the previous modes on exit. Yaw is read separately, so sample skew remains possible.

With ideal rollers and equal wheel scales, the mixer gives FL=f+s+q, FR=f−s−q and RL=f−s+q for forward, right and clockwise wheel travel components. The ideal inverse has full rank. It gives f=(FL+FR)/2, s=(FL−RL)/2 and q=(RL−FR)/2. The constrained estimator uses L=(FL+RL)/2 and R=FR (or mean FR/RR in four-channel mode). Thus ds=(L+R)/2 equals f−s/2 in the ideal three-channel model. Slip, binding, scale errors and roller losses invalidate that inverse. FL−RL and (R−L)/track−Δyaw are diagnostics. Neither uniquely observes physical drift. Measure lateral error independently on the floor.

`EncoderPose` starts at a known field pose (+X right, +Y forward, CCW yaw from +X). Signed int subtraction handles encoder wrap. Integrate the wrapped yaw increment once. With a=Δyaw/2, field displacement is ds·sinc(a)·[cos(h+a), sin(h+a)]. Velocity is displacement over monotonic sample time. Required channel direction and stall windows reset for low or reversing demand. Persistent residuals or bad samples invalidate the estimate until restart.

Pedro Core 2.1.2's follower sends independent translation and heading vectors to its drivetrain. Using that output would allow sideways correction. `PedroBridge` samples Pedro line/curve geometry once per leg (96 chords, inches to metres). Projection searches at most 16 chords forward. A binary search picks the arc-length lookahead. `PathTracker` uses body-left offset y and chord length d. A circle tangent to the body axis obeys d²=2·radius·y, so κ=2y/d² and ω=vκ with signed v, including reverse. Wheel speeds are v∓ω·track/2. Curvature, angular limit, braking distance, common saturation and wheel slew constrain demand. Power conversion assumes an approximately linear response up to the characterized power. Validate deadband, surface and loaded voltage on the robot. Final yaw is a separate pivot. Arrival requires measured position, heading, low velocity and zero requests for 150 ms.

`Mission` assigns one owner at a time. `Navigation` releases the tracker before vision rotation or local motion. `AutoBase` checks deadlines and faults before committing. Connections use measured pose, never a waypoint reset. Collection uses straight ingress and reverse egress with the lift down until measured clearance. Full mission and FLOWER remain hardware-locked. P1 and P6 have separate rear shooting headings. The staged dry run and the gated continuous REHEARSAL use camera feedback without mechanism hardware. See [the acceptance procedure](competition-path-dry-run.md).

## Scoring

`ShooterSubsystem` owns the coupled shaft. Both motors use `RUN_WITHOUT_ENCODER` and receive the same normalized command from one voltage-compensated PI controller. Only the right encoder provides position and velocity. `SpeedGate` checks feedback, settling, overspeed and recovery. Shaft speed alone cannot verify individual torque. Separate unloaded pulses in `Shooter RPM Tuning` test each motor with the other coasting. Only the diagnostic can command open-loop pulses and baseline power.

`ShotLock` checks the CELL, frame sequence, bearing, range and settling. Autonomous and Main LB + RT require both gates. Manual RT bypasses only the vision check. The shooter subsystem enforces channel, speed, freshness and fault checks before feeding. Test TeleOp never enables either output. See [physical acceptance](HARDWARE.md#competition-acceptance).
