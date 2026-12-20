package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.auto.FlowerCycle.Phase.*;
import static org.firstinspires.ftc.teamcode.auto.TimedRoute.*;
import static org.firstinspires.ftc.teamcode.config.RobotConfig.Vision.*;
import static org.firstinspires.ftc.teamcode.math.AngleMath.normalizeRadians;

import java.util.Arrays;
import org.firstinspires.ftc.teamcode.control.HorizontalAimController;
import org.firstinspires.ftc.teamcode.drive.AutoDrive;
import org.firstinspires.ftc.teamcode.drive.WheelSpeeds;
import org.firstinspires.ftc.teamcode.vision.TargetObservation;
import org.firstinspires.ftc.teamcode.vision.VisionMount;

/** Starts at the successful DIRECT SHOOT shutdown. All angles in radians, positions in inches. */
final class FlowerCycle {
    static final long MS = 1_000_000L;
    static final double HOME = Math.toRadians(270);
    static final double IN_PER_TICK = DryRoute.measuredScale(SafeCalibration.REPORTED_MM, 387.75) / Route.IN;
    // P4 stays on the supplied approach line at the earlier experimental X.
    static final double[] X = {58.924, 58.7151, 30.846, 30.6303, 16.0297};
    static final double[] Y = {7.7911, 29.1077, 29.4873, 47.2698, 46.91530930817946};

    static double distance(int i) { return Math.hypot(X[i+1]-X[i], Y[i+1]-Y[i]); }
    static double course(int i) {
        double angle = Math.atan2(Y[i+1]-Y[i], X[i+1]-X[i]) + (i == 0 ? Math.PI : 0);
        return angle < 0 ? angle + 2*Math.PI : angle;
    }

    // No measured deployed envelope, P4 underpass, START sweep or capacity limiter on file.
    static final class Acceptance {
        boolean sweptClear, fourPieceLimit, concurrentSpin, fallbackVerified;
        long downMs, upMs;
        double returnIn, fallbackRad;
        String block() {
            if (!sweptClear) return "P4 FLOWER / deployed return / START clearance unverified";
            if (!fourPieceLimit) return "Four-piece mechanical limit unverified";
            if (downMs <= 0 || downMs > 3000 || upMs <= 0 || upMs > 3000)
                return "Lift settling unverified";
            if (!(returnIn > 0 && returnIn <= 2)) return "Return tolerance unverified";
            return "";
        }
    }

    enum Phase { LINE, PIVOT, DOWN, PRIME, UP, AIM, SPIN, FEED, DONE, ABORT }
    final Acceptance checks;
    final long start;
    Phase phase;
    int leg;
    boolean returning, collecting, spinning;
    String reason = "", rejection = "inactive";
    WheelSpeeds wheels = WheelSpeeds.STOP;
    double x = X[0], y = Y[0], heading, target, actual, bearing = Double.NaN;
    long since, spinAt, feedMs;
    private long last, quiet, lastFrame;
    private double yaw, lockHeading;
    private final int[] previous = new int[3];
    final int[] delta = new int[3];
    private MotionPrimitive motion;
    private int direction;
    private final HorizontalAimController aim = new HorizontalAimController(AIM_KP,
            AIM_MIN_TURN, .35, AIM_TOLERANCE_RADIANS, AIM_BEARING_OFFSET_RADIANS, MAX_TARGET_AGE_NANOS);

    FlowerCycle(Acceptance checks, long start, long now, int[] ticks, double yaw, double heading) {
        this.checks = checks;
        this.start = start;
        this.yaw = yaw;
        this.heading = heading;
        last = quiet = now;
        System.arraycopy(ticks, 0, previous, 0, 3);
        if (!checks.block().isEmpty()) end(checks.block(), true);
        else line(now);
    }

    long left(long now) { return DEADLINE_MS - (now-start)/MS; }
    boolean done() { return phase == DONE || phase == ABORT; }
    void end(String why, boolean fault) {
        phase = fault ? ABORT : DONE;
        reason = why;
        wheels = WheelSpeeds.STOP;
        collecting = spinning = false;
    }

    private void enter(Phase next, long now) {
        phase = next;
        since = now;
        wheels = WheelSpeeds.STOP;
        motion = null;
    }

    private void line(long now) {
        enter(LINE, now);
        target = course(leg);
        direction = (leg == 0 ? -1 : 1) * (returning ? -1 : 1);
        actual = 0;
        motion = new MotionPrimitive.Straight(distance(leg)/IN_PER_TICK, leg == 3 ? .35 : .60);
        if (returning && leg == 0 && checks.concurrentSpin && left(now) > SPINUP_MS + 300)
            spinning = true;
    }

    private void pivot(long now) {
        enter(PIVOT, now);
        target = course(leg);
        double error = normalizeRadians(target-heading);
        if (Math.abs(error) < Math.toRadians(70) || Math.abs(error) > Math.toRadians(110)) {
            end("Unexpected pivot", true);
            return;
        }
        direction = error > 0 ? 1 : -1;
        motion = new MotionPrimitive.Turn(Math.abs(error));
        motion.allowScrub = true;
    }

    private void drive(long now, int[] ticks) {
        if (now-since >= (phase == LINE ? 4500 : 5000)*MS) {
            end("Leg timeout", true);
            return;
        }
        double error = normalizeRadians(target-heading);
        if (phase == LINE && Math.abs(error) > Math.toRadians(6)) {
            end("Line heading", true);
            return;
        }
        wheels = motion.step(now, ticks, yaw, motion.ready ? direction : 0);
        if (phase == LINE) {
            actual = motion.position * IN_PER_TICK;
            double forward = (wheels.frontLeft+wheels.frontRight)/2;
            if (forward != 0) {
                double limit = Math.min(.05, Math.abs(forward)/3);
                double turn = Math.max(-limit, Math.min(limit, -.7*error));
                double cap = leg == 3 ? .35 : .60;
                wheels = AutoDrive.mix(Math.copySign(Math.min(Math.abs(forward), cap-Math.abs(turn)), forward), turn);
            }
        } else if (Math.abs(wheels.frontLeft) > .60) {
            wheels = AutoDrive.mix(0, Math.copySign(.60, wheels.frontLeft));
        }
        if (!motion.done) return;
        if (!motion.settled || Math.abs(error) > Math.toRadians(3)) {
            end("Leg " + leg + " " + motion.state + " / heading check", true);
            return;
        }
        if (phase == PIVOT) {
            if (leg == 3 && !returning) {
                // Reserve the two short legs, intake lead and a shutdown margin.
                if (left(now) < checks.downMs + 5000) end("Insufficient collection/exit budget", false);
                else enter(DOWN, now);
            } else line(now);
            return;
        }
        int point = returning ? leg : leg+1;
        if (Math.hypot(x-X[point], y-Y[point]) > checks.returnIn) {
            end("Waypoint deviation P" + point, true);
        } else if (point == 4) {
            returnFromFlower(now);
        } else if (point == 0) {
            collecting = false;
            enter(UP, now);
        } else {
            if (left(now) < 600) { end("Insufficient pivot budget", false); return; }
            leg += returning ? -1 : 1;
            pivot(now);
        }
    }

    void returnFromFlower(long now) {
        returning = true;
        leg = 3;
        line(now);
    }

    private void sample(long now, int[] ticks, double nextYaw) {
        double dt = (now-last)*1e-9;
        if (ticks == null || ticks.length != 3 || !Double.isFinite(nextYaw) || dt <= 0 || dt > .1) {
            end("Sensor fault or loop gap", true);
            return;
        }
        double dh = normalizeRadians(nextYaw-yaw);
        if (Math.abs(dh) > 5*dt+.015) { end("IMU jump", true); return; }
        boolean moving = MotionPrimitive.PivotRest.powered(wheels) || Math.abs(dh) > .002;
        for (int i=0; i<3; i++) {
            delta[i] = ticks[i]-previous[i];
            if (Math.abs((long)delta[i]) > 2800*dt+2) { end("Encoder jump " + i, true); return; }
            previous[i] = ticks[i];
            moving |= delta[i] != 0;
        }
        if (moving) quiet = now;
        double ds = MotionPrimitive.forwardTicks(delta[0],delta[1],delta[2])*IN_PER_TICK*EncoderPose.sinc(dh/2);
        x += ds*Math.cos(heading+dh/2);
        y += ds*Math.sin(heading+dh/2);
        heading += dh;
        yaw = nextYaw;
        last = now;
        if ((phase == FEED || phase == SPIN) && (moving || Math.abs(heading-lockHeading) > Math.toRadians(3)))
            end("Moved during scoring", true);
    }

    void step(long now, int[] ticks, double nextYaw, TargetObservation raw) {
        if (done()) return;
        if (now < start || left(now) <= 150) { end("Deadline reserve", true); return; }
        sample(now, ticks, nextYaw);
        if (done()) return;
        long age = (now-since)/MS;
        switch (phase) {
            case LINE: case PIVOT: drive(now, ticks); break;
            case DOWN:
                if (age >= checks.downMs) { collecting = true; enter(PRIME, now); }
                break;
            case PRIME:
                if (age >= 150) line(now);
                break;
            case UP:
                if (age >= checks.upMs && now-quiet >= 250*MS) {
                    target = HOME;
                    enter(AIM, now);
                } else if (age > checks.upMs+500) end("Chassis not still", true);
                break;
            case AIM: align(now, raw); break;
            case SPIN:
                if (!bodyInside(heading)) { end("START wall envelope", true); return; }
                if (now-spinAt >= SPINUP_MS*MS) {
                    feedMs = Math.min(FEED_MS, left(now)-250);
                    if (feedMs <= 0) end("Skip second feed: budget", false);
                    else enter(FEED, now);
                }
                break;
            case FEED:
                if (age >= feedMs) end("Second feed complete", false);
                break;
            default: end("Invalid phase", true);
        }
    }

    private long poweredNs;
    private double aimMotion;
    private final int[] aimTicks = new int[3];
    private boolean sawTarget;

    // Necessary, never sufficient. Mechanical approval must also cover protrusions and drift.
    private boolean bodyInside(double angle) {
        return y + 1e-8 >= 7.7911*Math.abs(Math.sin(angle)) + 8*Math.abs(Math.cos(angle));
    }

    private void align(long now, TargetObservation raw) {
        // Accumulate response across short commands, even when frames are intermittent.
        if (wheels.frontLeft != 0) {
            int sign = wheels.frontLeft < 0 ? 1 : -1;
            aimMotion += sign*(heading-lastAimHeading);
            poweredNs += now-lastAimTime;
            for (int i=0; i<3; i++) aimTicks[i] += delta[i]*(i == 1 ? sign : -sign);
            if (aimMotion < -.05 || poweredNs >= 500*MS && (aimMotion < .01
                    || aimTicks[0] < 2 || aimTicks[1] < 2 || aimTicks[2] < 2)) {
                end("Aim response fault", true);
                return;
            }
            if (poweredNs >= 500*MS) {
                poweredNs = 0;
                aimMotion = 0;
                Arrays.fill(aimTicks, 0);
            }
        }
        lastAimHeading = heading;
        lastAimTime = now;
        wheels = WheelSpeeds.STOP;
        if (!bodyInside(heading)) { end("START wall envelope", true); return; }
        if (Math.hypot(x-X[0], y-Y[0]) > checks.returnIn || Math.abs(heading-HOME) > Math.toRadians(12)) {
            end("Outside return pose", true);
            return;
        }
        long need = spinning ? Math.max(0, SPINUP_MS-(now-spinAt)/MS) : SPINUP_MS;
        if (left(now) <= need+300) { end("Skip second shot: budget", false); return; }
        TargetObservation t = VisionMount.previousCamera(raw);
        bearing = t.bearingRadians;
        if (raw.visible) sawTarget = true;
        if (now-since >= AIM_MS*MS) {
            if (!sawTarget && checks.fallbackVerified && checks.fallbackRad > 0
                    && checks.fallbackRad <= Math.toRadians(3) && Math.abs(heading-HOME) <= checks.fallbackRad
                    && now-quiet >= 250*MS) lock(now);
            else end("Skip second shot: " + rejection, false);
            return;
        }
        if (!raw.visible) rejection = "missing";
        else if (!"RED AUDIENCE".equals(raw.identity)) rejection = "wrong cell";
        else if (!t.isFresh(now, MAX_TARGET_AGE_NANOS) || t.timestampNanos <= since
                || t.timestampNanos <= lastFrame) rejection = "stale/repeated";
        else if (!(t.rangeMeters >= .3 && t.rangeMeters <= 5 && Math.abs(bearing) <= Math.toRadians(12)))
            rejection = "range/bearing";
        else {
            lastFrame = t.timestampNanos;
            if (aim.isAligned(t, now)) {
                rejection = "settling";
                if (now-quiet >= 250*MS && t.timestampNanos > quiet) {
                    rejection = "aligned";
                    lock(now);
                }
            } else {
                // Reserve the full possible aim sweep before issuing any turn.
                if (!bodyInside(HOME + Math.toRadians(12))) {
                    end("No START pivot clearance", true);
                    return;
                }
                rejection = "correcting";
                wheels = AutoDrive.mix(0, aim.calculate(t, now));
            }
        }
    }

    private long lastAimTime;
    private double lastAimHeading;
    private void lock(long now) {
        lockHeading = heading;
        spinning = true;
        enter(SPIN, now);
    }
}
