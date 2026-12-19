package org.firstinspires.ftc.teamcode.auto;

import org.firstinspires.ftc.teamcode.config.RobotConfig.Vision;
import org.firstinspires.ftc.vision.VisionPortal.CameraState;
import org.firstinspires.ftc.teamcode.drive.AutoDrive;
import org.firstinspires.ftc.teamcode.drive.WheelSpeeds;
import org.firstinspires.ftc.teamcode.math.AngleMath;
import org.firstinspires.ftc.teamcode.vision.TargetObservation;
import org.firstinspires.ftc.teamcode.vision.VisionMount;

/** Drive-only diagnostic. The corner is a bounded surrogate for the uncalibrated P4/P5 route. */
final class VisionCross {
    enum State { CAMERA_WAIT, READY, NAVIGATE, APPROACH_TARGET_ZONE, ACQUIRE_APRILTAG, ALIGN_HEADING,
        VERIFY_ALIGNMENT, COMPLETE, ABORT }
    enum Frame { CAMERA, ROBOT, SHOOTER }

    static final String[] IDS = {"RED SCORING", "RED AUDIENCE", "BLUE SCORING", "BLUE AUDIENCE"};
    final MotionSequence route;
    final String id;
    final VisionMount camera, shooter;
    final Frame frame;
    static final double MIN_CAPTURE = .3, MAX_CAPTURE = 5;
    final double desiredRange;
    State state = State.CAMERA_WAIT;
    private static final long FRAME_TIMEOUT = 250_000_000L;
    private long cameraStart, stableSince, firstCapture, lastCapture;
    private int captures;
    long readyAt;
    boolean cameraFailed, targetFailed, allowScrub;

    private WheelSpeeds targetFailure(String why) {
        targetFailed = true;
        return abort(why);
    }
    String reason = "";
    TargetObservation previousCamera = TargetObservation.NONE;
    TargetObservation corrected = TargetObservation.NONE;
    WheelSpeeds output = WheelSpeeds.STOP;
    private final int[] prior = new int[3], check = new int[3], distance = new int[3];
    // 1797715550645: RL moved eight ticks against a 2.63% ramp command.
    // Allow up to two stopped RL noise bands only during initial take-up.
    static final int STARTUP_REVERSE_LIMIT = 10;
    private final int[] reverseTravel = new int[3];
    private long start, acquiredAfter, last, stillSince, lastFrame, checkTime;
    final int[] visionTravel = new int[3];
    private final MotionPrimitive.PivotRest pivotRest = new MotionPrimitive.PivotRest();
    private double yaw, commandYaw, headingTravel, stillYaw, yawRate;
    private int corrections, turns, previousDirection;
    private boolean reversed;
    private double candidateBearing, previousMagnitude;
    private long candidateFrame;
    private long settledAt;
    private double aimOffset;
    MotionPrimitive.Turn rotation;
    private TargetObservation anchor = TargetObservation.NONE;
    private int frames;

    VisionCross(int target, Frame frame, VisionMount camera, VisionMount shooter, double desiredRange) {
        this(target, frame, camera, shooter, desiredRange, null);
    }

    VisionCross(int target, Frame frame, VisionMount camera, VisionMount shooter, double desiredRange,
                DryRoute dry) {
        route = dry == null ? new MotionSequence(MotionSequence.Scenario.CORNER) : new MotionSequence(dry);
        if (dry != null && !dry.fault.isEmpty()) abort(dry.fault);
        id = IDS[target];
        this.frame = frame;
        this.camera = camera;
        this.shooter = shooter;
        this.desiredRange = desiredRange;
        if (frame == null || frame != Frame.CAMERA && (camera == null || !camera.valid())
                || frame == Frame.SHOOTER && (shooter == null || !shooter.valid())
                || !(desiredRange == 0 || desiredRange >= .5 && desiredRange <= 3))
            abort("Invalid mount or range");
    }

    void startCameraWait(long now) {
        cameraStart = now;
    }

    /** Called before any motion processing. A lost stream never auto-rearms. */
    boolean cameraReady(long now, CameraState sdk, double fps, long capture) {
        if (done()) return false;
        boolean streaming = sdk == CameraState.STREAMING;
        boolean live = streaming && Double.isFinite(fps) && fps > 0
                && capture > cameraStart && capture <= now && now - capture <= FRAME_TIMEOUT;
        if (state != State.CAMERA_WAIT) {
            if (live && capture >= lastCapture) {
                lastCapture = capture;
                return true;
            }
            return cameraFailure(streaming ? "Camera frames stopped" : "Camera stream lost: " + sdk);
        }
        if (sdk == CameraState.ERROR || sdk == CameraState.CAMERA_DEVICE_CLOSED
                || sdk == CameraState.CLOSING_CAMERA_DEVICE)
            return cameraFailure("Camera initialization failed: " + sdk);
        if (now - cameraStart >= 6_000_000_000L)
            return cameraFailure("Camera startup timeout: " + sdk);
        if (!live || capture < lastCapture || capture - lastCapture > FRAME_TIMEOUT) captures = 0;
        if (!live) return false;
        if (captures == 0) {
            stableSince = now;
            firstCapture = capture;
        }
        if (capture != lastCapture || captures == 0) captures++;
        lastCapture = capture;
        if (captures < 3 || now - stableSince < 300_000_000L
                || capture - firstCapture < 300_000_000L) return false;
        readyAt = now;
        state = State.READY;
        return true;
    }

    private boolean cameraFailure(String message) {
        cameraFailed = true;
        abort(message);
        return false;
    }

    TargetObservation project(TargetObservation raw) {
        previousCamera = VisionMount.previousCamera(raw);
        if (frame == Frame.CAMERA) return previousCamera;
        return camera.project(previousCamera, frame == Frame.ROBOT ? VisionMount.ROBOT : shooter);
    }

    boolean done() { return state == State.COMPLETE || state == State.ABORT; }

    WheelSpeeds abort(String why) {
        state = State.ABORT;
        reason = why;
        return output = WheelSpeeds.STOP;
    }

    WheelSpeeds step(long now, int[] ticks, double heading, TargetObservation raw,
                     boolean clear, boolean held, boolean cancel) {
        if (done()) return WheelSpeeds.STOP;
        if (cancel || route.active && !held) return abort("Operator abort");
        if (state == State.CAMERA_WAIT) return output = WheelSpeeds.STOP;
        if (route.active && now - start >= 29_000_000_000L) return abort("Cross timeout");
        if (ticks == null || ticks.length != 3 || !Double.isFinite(heading))
            return abort("Invalid drive sensors");
        if (!route.done) {
            output = route.step(now, ticks, heading, clear, held, false);
            if (route.active && state == State.READY) {
                start = now;
                state = State.NAVIGATE;
            }
            if (route.dry == null && route.index == 2) state = State.APPROACH_TARGET_ZONE;
            if (!route.done) return output;
            if (!route.motion.settled) return abort(route.motion.state);
            if (route.dry != null && !route.dry.segment.align) {
                state = State.COMPLETE;
                reason = "Settled " + route.dry.segment;
                return output = WheelSpeeds.STOP;
            }
            beginAlignment(now, ticks, heading, 0);
            return output = WheelSpeeds.STOP;
        }
        return fineAlignment(now, ticks, heading, raw);
    }

    // Mission and staged dry runs use the same guards, fresh-frame window and turn controller.
    void beginAlignment(long now, int[] ticks, double heading, double offset) {
        if (done()) return;
        if (ticks == null || ticks.length != 3 || !Double.isFinite(heading + offset)) {
            abort("Invalid alignment origin");
            return;
        }
        state = State.ACQUIRE_APRILTAG;
        aimOffset = offset;
        last = stillSince = acquiredAfter = now;
        stillYaw = yaw = heading;
        System.arraycopy(ticks, 0, prior, 0, 3);
    }

    WheelSpeeds fineAlignment(long now, int[] ticks, double heading, TargetObservation raw) {
        if (done()) return WheelSpeeds.STOP;
        if (ticks == null || ticks.length != 3 || !Double.isFinite(heading))
            return abort("Invalid alignment sensors");
        corrected = project(raw);
        double dt = (now - last) * 1e-9;
        double dh = AngleMath.normalizeRadians(heading - yaw);
        last = now;
        yaw = heading;
        if (dt <= 0 || dt > .1 || Math.abs(dh) > 5 * dt + .015)
            return abort("IMU jump or loop gap");
        headingTravel += Math.abs(dh);
        if (headingTravel > Math.toRadians(35)) return targetFailure("Vision heading limit");
        yawRate += dt / (.07 + dt) * (dh / dt - yawRate);
        if (allowScrub) {
            if (pivotRest.moved(ticks, yaw, dh, dt, output)) stillSince = now;
        } else if (Math.abs(dh) > .002 || Math.abs(yawRate) > .05
                || Math.abs(AngleMath.normalizeRadians(yaw - stillYaw)) > .005) {
            stillSince = now;
            stillYaw = yaw;
        }
        int pair = 0;
        for (int i = 0; i < 3; i++) {
            int delta = ticks[i] - prior[i];
            prior[i] = ticks[i];
            if (Math.abs((long) delta) > 2800 * dt + 2) return abort("Encoder jump " + i);
            if (i != 1) pair += i == 0 ? delta : -delta;
            visionTravel[i] += delta;
            distance[i] += Math.abs(delta);
            double power = i == 1 ? output.frontRight : output.frontLeft;
            // Attribute this interval to the previous command. Track retreat from
            // best progress, even after a long forward run. Never count a held
            // reading again when the startup allowance expires.
            int advance = (int)Math.signum(power) * delta;
            reverseTravel[i] = power == 0 ? 0 : Math.max(0, reverseTravel[i] - advance);
            boolean starting = rotation != null && Math.abs(power) <= .20
                    && now - checkTime <= 200_000_000L;
            if (advance < 0 && reverseTravel[i] > (starting ? STARTUP_REVERSE_LIMIT : 5))
                return abort("Reversed vision encoder " + i);
            if (distance[i] > 500) return targetFailure("Vision encoder limit " + i);
            if (!allowScrub && delta != 0) stillSince = now;
        }
        if (output.frontLeft * output.frontRight < 0
                && Math.signum(output.frontLeft) * AngleMath.normalizeRadians(yaw - commandYaw) > .04)
            return abort("Wrong vision turn direction");
        if (!allowScrub && Math.abs(pair) > 1500 * dt + 4) return abort("FL/RL mismatch");
        if (route.dry != null) {
            route.dry.sample(ticks, heading);
            if (!route.dry.fault.isEmpty()) return abort(route.dry.fault);
            if (route.dry.error > 40 * route.dry.scale) return abort("Vision endpoint displacement");
        }
        if (now - acquiredAfter >= 8_000_000_000L) return targetFailure("Vision timeout");
        boolean acquiring = state == State.ACQUIRE_APRILTAG;
        if (acquiring && now - acquiredAfter >= 3_000_000_000L) return targetFailure("Acquisition timeout");
        if (raw == null || !raw.visible || raw.timestampNanos <= acquiredAfter) {
            if (acquiring) return WheelSpeeds.STOP;
            return targetFailure("Target lost");
        }
        if (!id.equals(raw.identity)) return targetFailure("Wrong target");
        if (!raw.isFresh(now, Vision.MAX_TARGET_AGE_NANOS) || raw.timestampNanos < lastFrame
                || lastFrame != 0 && raw.timestampNanos - lastFrame > Vision.MAX_TARGET_AGE_NANOS)
            return targetFailure("Stale or reordered frame");
        if (!corrected.visible || raw.rangeMeters < MIN_CAPTURE || raw.rangeMeters > MAX_CAPTURE
                || corrected.rangeMeters < MIN_CAPTURE || corrected.rangeMeters > MAX_CAPTURE
                || Math.abs(corrected.bearingRadians) > Math.toRadians(30))
            return targetFailure("Invalid target or outside capture limits");
        boolean fresh = raw.timestampNanos > lastFrame;
        lastFrame = raw.timestampNanos;
        if (acquiring) {
            state = State.ALIGN_HEADING;
            return WheelSpeeds.STOP;
        }

        double bearing = corrected.bearingRadians - aimOffset;
        if (Math.abs(bearing) > Math.toRadians(30)) return targetFailure("Aim outside capture limits");
        double rangeError = desiredRange == 0 ? 0 : corrected.rangeMeters - desiredRange;
        if (Math.abs(rangeError) > .4) return abort("Outside range approach limit");
        if (lastFrame <= settledAt) return output = WheelSpeeds.STOP;
        boolean rotate = Math.abs(bearing) > Vision.AIM_TOLERANCE_RADIANS;
        if (!rotate) candidateFrame = 0;
        if (rotation != null || rotate) {
            state = State.ALIGN_HEADING;
            frames = 0;
            return output = align(now, ticks, bearing, fresh);
        }
        if (Math.abs(rangeError) > .05) {
            state = State.ALIGN_HEADING;
            frames = 0;
            // Rear view: a positive range error requires reverse drive. Reject side-facing geometry.
            double axis = frame == Frame.SHOOTER ? shooter.yaw : 0;
            if (Math.cos(axis + bearing) < .5) return abort("Unsafe rear approach angle");
            double forward = -Math.copySign(Math.min(.26, .17 + .4 * Math.abs(rangeError)), rangeError);
            if (Math.signum(output.frontLeft) != Math.signum(forward)) {
                if (output != WheelSpeeds.STOP) {
                    stillSince = now;
                    return output = WheelSpeeds.STOP;
                }
                if (now - stillSince < 150_000_000L || !fresh || lastFrame < stillSince)
                    return WheelSpeeds.STOP;
                if (++corrections > 5) return targetFailure("Vision correction limit");
                checkpoint(now, ticks);
            }
            if (now - checkTime >= 600_000_000L) {
                for (int i = 0; i < 3; i++) {
                    if (Math.signum(forward) * (ticks[i] - check[i]) < 2)
                        return abort("Stall or reversed encoder " + i);
                }
                checkpoint(now, ticks);
            }
            double ramp = Math.abs(output.frontLeft) + dt;
            return output = AutoDrive.mix(Math.copySign(Math.min(ramp, Math.abs(forward)), forward), 0);
        }

        state = State.VERIFY_ALIGNMENT;
        if (output != WheelSpeeds.STOP) stillSince = now;
        output = WheelSpeeds.STOP;
        if (lastFrame - stillSince < 150_000_000L) {
            frames = 0;
        } else if (fresh) {
            if (frames == 0 || Math.abs(anchor.rangeMeters - corrected.rangeMeters) > .03
                    || Math.abs(anchor.bearingRadians - corrected.bearingRadians) > Math.toRadians(1)
                    || Math.abs(AngleMath.normalizeRadians(anchor.yawRadians - corrected.yawRadians))
                            > Math.toRadians(2)) {
                frames = 0;
                anchor = corrected;
            }
            if (++frames >= 3 && lastFrame - anchor.timestampNanos >= 150_000_000L) {
                state = State.COMPLETE;
                reason = "Stable " + frame + " alignment";
            }
        }
        return output;
    }

    private WheelSpeeds align(long now, int[] ticks, double bearing, boolean fresh) {
        if (rotation == null) {
            if (output != WheelSpeeds.STOP) {
                stillSince = now;
                return WheelSpeeds.STOP;
            }
            if (!fresh || lastFrame <= stillSince) return WheelSpeeds.STOP;
            // Temporal hysteresis: a lone out-of-band frame cannot arm a turn or a reversal.
            if (candidateFrame <= stillSince || Math.abs(bearing - candidateBearing) > Math.toRadians(1)) {
                candidateFrame = lastFrame;
                candidateBearing = bearing;
                return WheelSpeeds.STOP;
            }
            long confirmation = turns == 0 ? 80_000_000L : 150_000_000L;
            if (lastFrame - candidateFrame < confirmation || now - stillSince < 150_000_000L)
                return WheelSpeeds.STOP;
            int direction = bearing > 0 ? 1 : -1;
            if (++turns > 3 || ++corrections > 5) return targetFailure("Vision correction limit");
            if (previousDirection != 0 && Math.abs(bearing) >= previousMagnitude - Math.toRadians(1))
                return targetFailure("No vision alignment progress");
            if (previousDirection != 0 && direction != previousDirection) {
                if (reversed) return targetFailure("Vision reversal limit");
                reversed = true;
            }
            previousMagnitude = Math.abs(bearing);
            previousDirection = direction;
            candidateFrame = 0;
            commandYaw = yaw;
            checkTime = 0;
            rotation = MotionPrimitive.Turn.forVision(now, ticks, yaw, bearing);
            rotation.allowScrub = allowScrub;
            return WheelSpeeds.STOP;
        }
        WheelSpeeds wheels = rotation.followBearing(now, ticks, yaw, bearing);
        if (!rotation.done) {
            if (checkTime == 0 && MotionPrimitive.PivotRest.powered(wheels)) checkTime = now;
            return wheels;
        }
        if (!rotation.settled) return abort(rotation.state);
        rotation = null;
        settledAt = stillSince = now;
        return WheelSpeeds.STOP;
    }

    String phase() {
        return rotation != null ? rotation.state : route.motion.state;
    }

    private void checkpoint(long now, int[] ticks) {
        System.arraycopy(ticks, 0, check, 0, ticks.length);
        commandYaw = yaw;
        checkTime = now;
    }
}
