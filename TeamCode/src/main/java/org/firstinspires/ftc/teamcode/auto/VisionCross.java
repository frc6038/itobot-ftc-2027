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
    final MotionSequence route = new MotionSequence(MotionSequence.Scenario.CORNER);
    final String id;
    final VisionMount camera, shooter;
    final Frame frame;
    final double desiredRange;
    State state = State.CAMERA_WAIT;
    private static final long FRAME_TIMEOUT = 250_000_000L;
    private long cameraStart, stableSince, firstCapture, lastCapture;
    private int captures;
    long readyAt;
    boolean cameraFailed;
    String reason = "";
    TargetObservation previousCamera = TargetObservation.NONE;
    TargetObservation corrected = TargetObservation.NONE;
    WheelSpeeds output = WheelSpeeds.STOP;
    private final int[] prior = new int[3], check = new int[3], distance = new int[3];
    private long start, acquiredAfter, last, stillSince, lastFrame, checkTime;
    final int[] visionTravel = new int[3];
    private double yaw, commandYaw, headingTravel, stillYaw, yawRate;
    private int corrections;
    private TargetObservation anchor = TargetObservation.NONE;
    private int frames;

    VisionCross(int target, Frame frame, VisionMount camera, VisionMount shooter, double desiredRange) {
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
        corrected = project(raw);
        if (!route.done) {
            output = route.step(now, ticks, heading, clear, held, false);
            if (route.active && state == State.READY) {
                start = now;
                state = State.NAVIGATE;
            }
            if (route.index == 2) state = State.APPROACH_TARGET_ZONE;
            if (!route.done) return output;
            if (!route.motion.settled) return abort(route.motion.state);
            state = State.ACQUIRE_APRILTAG;
            last = stillSince = acquiredAfter = now;
            stillYaw = yaw = heading;
            System.arraycopy(ticks, 0, prior, 0, ticks.length);
            return output = WheelSpeeds.STOP;
        }

        double dt = (now - last) * 1e-9;
        double dh = AngleMath.normalizeRadians(heading - yaw);
        last = now;
        yaw = heading;
        if (dt <= 0 || dt > .1 || Math.abs(dh) > 5 * dt + .015)
            return abort("IMU jump or loop gap");
        headingTravel += dh;
        if (Math.abs(headingTravel) > Math.toRadians(35)) return abort("Vision heading limit");
        yawRate += dt / (.07 + dt) * (dh / dt - yawRate);
        if (Math.abs(dh) > .002 || Math.abs(yawRate) > .05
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
            if (power != 0 && Math.signum(power) * (ticks[i] - check[i]) < -5)
                return abort("Reversed vision encoder " + i);
            if (distance[i] > 500) return abort("Vision encoder limit " + i);
            if (delta != 0) stillSince = now;
        }
        if (output.frontLeft * output.frontRight < 0
                && Math.signum(output.frontLeft) * AngleMath.normalizeRadians(yaw - commandYaw) > .04)
            return abort("Wrong vision turn direction");
        if (Math.abs(pair) > 1500 * dt + 4) return abort("FL/RL mismatch");
        if (now - acquiredAfter >= 8_000_000_000L) return abort("Vision timeout");
        boolean acquiring = state == State.ACQUIRE_APRILTAG;
        if (acquiring && now - acquiredAfter >= 3_000_000_000L) return abort("Acquisition timeout");
        if (raw == null || !raw.visible || raw.timestampNanos <= acquiredAfter) {
            if (acquiring) return WheelSpeeds.STOP;
            return abort("Target lost");
        }
        if (!id.equals(raw.identity)) return abort("Wrong target");
        if (!raw.isFresh(now, Vision.MAX_TARGET_AGE_NANOS) || raw.timestampNanos < lastFrame
                || lastFrame != 0 && raw.timestampNanos - lastFrame > Vision.MAX_TARGET_AGE_NANOS)
            return abort("Stale or reordered frame");
        if (!corrected.visible || raw.rangeMeters < .3 || raw.rangeMeters > 5
                || corrected.rangeMeters < .3 || corrected.rangeMeters > 5
                || Math.abs(corrected.bearingRadians) > Math.toRadians(30))
            return abort("Invalid target or outside capture limits");
        boolean fresh = raw.timestampNanos > lastFrame;
        lastFrame = raw.timestampNanos;
        if (acquiring) {
            state = State.ALIGN_HEADING;
            return WheelSpeeds.STOP;
        }

        double bearing = corrected.bearingRadians;
        double rangeError = desiredRange == 0 ? 0 : corrected.rangeMeters - desiredRange;
        if (Math.abs(rangeError) > .4) return abort("Outside range approach limit");
        boolean rotate = Math.abs(bearing) > Vision.AIM_TOLERANCE_RADIANS;
        boolean translate = !rotate && Math.abs(rangeError) > .05;
        if (rotate || translate) {
            state = State.ALIGN_HEADING;
            frames = 0;
            // Reserve torque for breakaway. Reduce effort once the IMU sees rotation.
            double effort = Math.max(.18, .46 - .35 * Math.abs(yawRate));
            double turn = rotate ? -Math.copySign(effort, bearing) : 0;
            // Rear view: a positive range error requires reverse drive. Reject side-facing geometry.
            double axis = frame == Frame.SHOOTER ? shooter.yaw : 0;
            if (translate && Math.cos(axis + bearing) < .5) return abort("Unsafe rear approach angle");
            double forward = translate ? -Math.copySign(Math.min(.26, .17 + .4 * Math.abs(rangeError)), rangeError) : 0;
            if (Math.signum(output.frontLeft) != Math.signum(forward + turn)
                    || Math.signum(output.frontRight) != Math.signum(forward - turn)) {
                if (output != WheelSpeeds.STOP) {
                    stillSince = now;
                    return output = WheelSpeeds.STOP;
                }
                if (now - stillSince < 150_000_000L || !fresh || lastFrame < stillSince)
                    return WheelSpeeds.STOP;
                if (++corrections > 5) return abort("Vision correction limit");
                checkpoint(now, ticks);
            }
            if (now - checkTime >= 600_000_000L) {
                for (int i = 0; i < 3; i++) {
                    double power = i == 1 ? output.frontRight : output.frontLeft;
                    if (Math.signum(power) * (ticks[i] - check[i]) < 2)
                        return abort("Stall or reversed encoder " + i);
                }
                if (rotate && -Math.signum(turn) * AngleMath.normalizeRadians(yaw - commandYaw) < .01)
                    return abort("Missing turn response");
                checkpoint(now, ticks);
            }
            double ramp = Math.abs(output.frontLeft) + dt;
            double factor = Math.min(1, ramp / Math.abs(forward + turn));
            return output = AutoDrive.mix(forward * factor, turn * factor);
        }

        state = State.VERIFY_ALIGNMENT;
        if (output != WheelSpeeds.STOP) stillSince = now;
        output = WheelSpeeds.STOP;
        if (lastFrame - stillSince < 150_000_000L) {
            frames = 0;
        } else if (fresh) {
            if (frames == 0 || Math.abs(anchor.rangeMeters - corrected.rangeMeters) > .03
                    || Math.abs(anchor.bearingRadians - bearing) > Math.toRadians(1)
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

    private void checkpoint(long now, int[] ticks) {
        System.arraycopy(ticks, 0, check, 0, ticks.length);
        commandYaw = yaw;
        checkTime = now;
    }
}
