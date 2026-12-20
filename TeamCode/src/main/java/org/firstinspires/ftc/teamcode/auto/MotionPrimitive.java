package org.firstinspires.ftc.teamcode.auto;

import org.firstinspires.ftc.teamcode.config.RobotConfig.Vision;
import org.firstinspires.ftc.teamcode.drive.AutoDrive;
import org.firstinspires.ftc.teamcode.drive.WheelSpeeds;
import org.firstinspires.ftc.teamcode.math.AngleMath;

/** Single-use, relative diagnostic motion. Positive yaw is counterclockwise. */
abstract class MotionPrimitive {
    static final double MAX_POWER = 1.0;
    private final int[] prior = new int[3];
    final int[] travel = new int[3], checkpoint = new int[3];
    private long last;
    long start, stillSince, checkTime;
    private boolean initialized;
    private PivotRest pivotRest;
    private WheelSpeeds previousOutput = WheelSpeeds.STOP;

    boolean braking, settled, allowScrub;
    // VisionCross qualifies direction against the preceding output on camera turns.
    // Keep an independent absolute bound here, including while coasting.
    final int reverseLimit;
    final boolean vision;

    MotionPrimitive() { this(false); }

    private MotionPrimitive(boolean vision) {
        this.vision = vision;
        reverseLimit = vision ? VisionCross.STARTUP_REVERSE_LIMIT : 5;
    }

    int sign;
    double angularRate;
    boolean done, ready;
    double position, speed, yaw, turn;
    String state = "Release controls, wait still, then hold LB+RB + up/down";

    // The caller times the continuous quiet window. Bound peak-to-peak travel
    // across it, not each delta: a slow roll must not count as standstill.
    static final class PivotRest {
        private final int[] origin = new int[3], low = new int[3], high = new int[3];
        private double anchor = Double.NaN, rate;

        static boolean powered(WheelSpeeds w) {
            return w.frontLeft != 0 || w.frontRight != 0 || w.rearLeft != 0 || w.rearRight != 0;
        }

        boolean moved(int[] ticks, double heading, double dh, double dt, WheelSpeeds previous) {
            rate += dt / (.07 + dt) * (dh / dt - rate);
            boolean reset = powered(previous)
                    || !Double.isFinite(anchor) || Math.abs(rate) >= .05
                    || Math.abs(AngleMath.normalizeRadians(heading - anchor)) > .005;
            for (int i = 0; i < 3; i++) {
                int offset = ticks[i] - origin[i];
                low[i] = Math.min(low[i], offset);
                high[i] = Math.max(high[i], offset);
                // Hub 1797714646864: stationary fronts, RL oscillating by several ticks.
                if ((long)high[i] - low[i] > (i == 2 ? 5 : 2)) reset = true;
            }
            if (reset) {
                anchor = heading;
                for (int i = 0; i < 3; i++) {
                    origin[i] = ticks[i];
                    low[i] = high[i] = 0;
                }
            }
            return reset;
        }
    }

    WheelSpeeds end(String reason) {
        done = true;
        state = reason;
        return WheelSpeeds.STOP;
    }

    final WheelSpeeds step(long now, int[] ticks, double heading, int request) {
        if (done) return WheelSpeeds.STOP;
        if (ticks == null || ticks.length != 3 || !Double.isFinite(heading))
            return end("Invalid sensors");
        if (!initialized) {
            System.arraycopy(ticks, 0, prior, 0, prior.length);
            last = stillSince = now;
            yaw = heading;
            initialized = true;
            return WheelSpeeds.STOP;
        }
        // forVision arms one sample before it can issue power. Still check
        // that interval for jumps, but don't credit it as a motor response.
        boolean armedOnly = vision && last == start;
        double dt = (now - last) * 1e-9;
        last = now;
        double dh = AngleMath.normalizeRadians(heading - yaw);
        yaw = heading;
        if (dt <= 0 || dt > .1 || Math.abs(dh) > 5 * dt + .015)
            return end("Loop gap or IMU jump");
        if (allowScrub) {
            if (pivotRest == null) pivotRest = new PivotRest();
            if (pivotRest.moved(ticks, heading, dh, dt, previousOutput)) stillSince = now;
        } else if (Math.abs(dh) > .002) stillSince = now;
        int pairDelta = 0;
        for (int i = 0; i < prior.length; i++) {
            int delta = ticks[i] - prior[i];
            prior[i] = ticks[i];
            if (Math.abs((long) delta) > 2800 * dt + 2) return end("Encoder jump " + i);
            if (!armedOnly && allowScrub && !braking && sign != 0
                    && (i == 1 ? sign : -sign) * delta < -reverseLimit)
                return end("Reversed encoder " + i);
            if (i == 0) pairDelta += delta;
            if (i == 2) pairDelta -= delta;
            if (!allowScrub && delta != 0) stillSince = now;
            if (!armedOnly && sign != 0) travel[i] += delta;
        }
        if (!allowScrub && Math.abs(pairDelta) > 1500 * dt + 4) return end("FL/RL rate mismatch");
        if (sign == 0) {
            ready = now - stillSince >= 250_000_000L;
            state = ready ? "Ready: hold LB+RB + up/down" : "Release controls and wait still";
            if (request == 0) return WheelSpeeds.STOP;
            if (!ready || Math.abs(request) != 1) return end("Invalid start");
            begin(now, request);
        } else {
            if (request != sign) return end("Operator abort");
            turn += dh;
            angularRate += dt / (.07 + dt) * (dh / dt - angularRate);
        }
        WheelSpeeds result = control(now, dt);
        if (allowScrub) previousOutput = result;
        return result;
    }

    final boolean stillAtBoundary(long now, int[] ticks, double heading) {
        return now > last && now - last <= 100_000_000L && java.util.Arrays.equals(prior, ticks)
                && Math.abs(AngleMath.normalizeRadians(heading - yaw)) <= .002;
    }

    final void begin(long now, int direction) {
        sign = direction;
        start = checkTime = now;
        state = "Drive";
    }

    final WheelSpeeds settle(boolean withinTolerance) {
        settled = withinTolerance;
        return end(settled ? "Settled" : "Outside provisional tolerance");
    }

    abstract WheelSpeeds control(long now, double dt);

    static double forwardTicks(int fl, int fr, int rl) {
        return (fl + 2.0 * fr + rl) / 4;
    }

    static final class Straight extends MotionPrimitive {
        static final int TARGET = 400;
        // 19 Dec odometry: fastest complete coast trace starts at 1200 ticks/s, lower
        // observed equivalent deceleration 2237 ticks/s². Retain the 1700 margin.
        static final double CRUISE_TPS = 1200, DECEL = 1700;
        private static final double OBSERVED_PEAK_CENTER_TPS = 1675;
        private static final int MAX_ATTEMPTS = 2, MAX_SHORTFALL = 200;
        private static final long RECOVERY_NS = 3_000_000_000L;
        private static final double PRECISION_POWER = .55, PRECISION_TPS = 200;
        // SAFE AUTO only. Session 1797709937945 went from 2 to 26 to 65
        // ticks of left-wheel disagreement as the old ramp reached 83%.
        private static final double SAFE_RISE = 1.4, SAFE_CAP = .65, SLIP_CAP = .32;
        private static final int PAIR_WARNING = 8;
        private int previousExcess;
        private double power, approachSpeed;
        private long recoveryStart;
        private double recoveryLimit;
        private final int[] approachStart = new int[3];
        private int attempts;
        private final DryRoute path;

        private final double targetTicks, powerLimit;

        Straight() { this(null); }
        Straight(DryRoute path) { this(path, TARGET, MAX_POWER); }
        Straight(double targetTicks, double powerLimit) { this(null, targetTicks, powerLimit); }

        private Straight(DryRoute path, double targetTicks, double powerLimit) {
            this.path = path;
            this.targetTicks = targetTicks;
            this.powerLimit = powerLimit;
        }

        private WheelSpeeds afterStop(long now, double remaining) {
            // Even a short correction ending before the 400 ms watchdog must
            // have received a forward response from each encoder.
            if (attempts > 0) {
                for (int i = 0; i < travel.length; i++)
                    if (travel[i] - approachStart[i] < 2) return end("Recovery stall " + i);
            }
            if (Math.abs(remaining) <= 40)
                return settle(path != null || Math.abs(turn) <= Math.toRadians(3));
            // MEASURE and the original diagnostics remain single-shot.
            if (path == null || !path.safeStraight()) return settle(false);
            if (remaining < 0) return end("Endpoint overshoot");
            if (remaining > MAX_SHORTFALL || attempts >= MAX_ATTEMPTS)
                return end("Endpoint recovery limit");
            if (Math.abs(path.steering) > Math.toRadians(10)) return end("Unsafe recovery heading");
            if (attempts == 0) {
                recoveryStart = now;
                recoveryLimit = position + remaining + 40;
            }
            attempts++;
            braking = false;
            power = 0;
            // Refresh only the per-wheel progress watchdog. Keep leg start, travel,
            // yaw history and the original field endpoint across both attempts.
            System.arraycopy(travel, 0, approachStart, 0, travel.length);
            System.arraycopy(travel, 0, checkpoint, 0, travel.length);
            checkTime = now;
            state = "Precision approach " + attempts;
            return WheelSpeeds.STOP;
        }

        @Override
        WheelSpeeds control(long now, double dt) {
            double old = position;
            position = forwardTicks(travel[0], travel[1], travel[2]);
            double measured = (position - old) / dt;
            speed += dt / (.07 + dt) * (measured - speed);
            double remaining = path == null ? targetTicks - sign * position : path.remainingTicks();
            boolean precision = attempts > 0;
            if (path != null && path.safeStraight() && (braking || precision))
                remaining = path.signedLineTicks();
            if (precision) {
                if (now - recoveryStart >= RECOVERY_NS) return end("Endpoint recovery timeout");
                if (position > recoveryLimit) return end("Endpoint recovery travel limit");
                for (int i = 0; i < travel.length; i++)
                    if (travel[i] - checkpoint[i] < -5) return end("Reversed recovery encoder " + i);
            }
            if (path != null && (position > 5100 || !braking && remaining > 40
                    && Math.abs(path.steering) > Math.toRadians(10))) return end("Path heading/travel limit");
            if (now - start >= (path == null ? 4_000_000_000L : 18_000_000_000L) || remaining < -100) return end("Travel limit");
            if (Math.abs(turn) > Math.toRadians(10)) return end("Heading limit");
            int pairError = Math.abs(travel[0] - travel[2]);
            if (pairError > 60) return end("FL/RL mismatch");
            for (int n : travel) if (sign * n < -5) return end("Reversed encoder");
            if (!braking && now - checkTime >= (checkTime == start ? 600_000_000L : 400_000_000L)) {
                for (int i = 0; i < travel.length; i++) {
                    int motion = sign * (travel[i] - checkpoint[i]);
                    if (motion < 2) return end("Stall or reversed encoder " + i);
                    checkpoint[i] = travel[i];
                }
                checkTime = now;
            }
            double v = Math.max(0, sign * speed);
            // Use the faster estimate on acceleration. Allow at least one control
            // interval before braking takes effect, including on a delayed sample.
            double lead = Math.max(.05, dt);
            approachSpeed += dt / (.025 + dt) * (sign * measured - approachSpeed);
            double approach = Math.max(v, approachSpeed);
            double brakeDistance = approach * approach / (2 * DECEL) + lead * approach;
            if (!braking && remaining <= Math.max(4, brakeDistance + (precision ? 10 : 0))) {
                braking = true;
                stillSince = now;
                state = "Settling";
            }
            if (braking) {
                if (now - stillSince >= 250_000_000L)
                    return afterStop(now, remaining);
                return WheelSpeeds.STOP;
            }
            // Aim below the stopping envelope. Torque follows measured speed error
            // in either direction, with extra breakaway effort only away from the end.
            double desired = Math.min(CRUISE_TPS, Math.sqrt(DECEL * (remaining - lead * approach)));
            // At 200 ticks/s the existing stop model predicts 22-32 ticks of
            // coast. Reserve another 10 ticks and shed breakaway effort on motion.
            if (precision) desired = Math.min(desired, PRECISION_TPS);
            double effort;
            double cap = precision ? PRECISION_POWER : powerLimit;
            if (precision) {
                effort = .22 + .0012 * (desired - approach);
                if (approach < 40) effort = cap;
            } else {
                effort = desired / OBSERVED_PEAK_CENTER_TPS + .6 * (desired - v) / CRUISE_TPS;
                effort = Math.max(.15, effort) + .001 * Math.max(0, 250 - v);
                if (v < 40 && remaining > 120) effort = MAX_POWER;
            }
            boolean safeCruise = !precision && path != null && path.safeStraight();
            double rise = safeCruise ? SAFE_RISE : 2.2;
            double ramp = now == start ? 0 : power + rise * Math.min(dt, .04);
            if (safeCruise) {
                // Shed torque immediately on growing slip, even below the ceiling.
                // A shrinking gap only releases the cap through the normal ramp.
                int excess = Math.max(0, pairError - PAIR_WARNING);
                cap = Math.max(SLIP_CAP, SAFE_CAP - .014 * excess);
                if (excess > previousExcess)
                    ramp = Math.min(power, Math.max(SLIP_CAP, power - .012 * (excess - previousExcess)));
                previousExcess = excess;
            }
            power = Math.min(ramp, Math.max(0, Math.min(cap, effort)));
            double headingError = path == null ? turn : remaining <= 40 ? 0 : -path.steering;
            double correction = Math.max(-.05, Math.min(.05, .7 * headingError));
            correction = Math.copySign(Math.min(Math.abs(correction), power / 3), correction);
            return AutoDrive.mix(sign * Math.min(power, cap - Math.abs(correction)), correction);
        }
    }

    static final class Turn extends MotionPrimitive {
        static final double TURN_MAX_POWER = MAX_POWER;
        private static final long STARTUP_TIMEOUT_NS = 1_500_000_000L;
        private static final long RESPONSE_NS = 550_000_000L;
        final double angle;
        private boolean visualStop;
        double demand;
        private double checkpointYaw, power, load;
        private boolean moving, watching, trimmed;
        private int trimSign;
        private static final double TOLERANCE = Math.toRadians(3);
        private static final long RECOVERY_NS = 320_000_000L;
        private long slowSince = -1, recoveryStart;
        private double recoveryYaw;
        private final int[] recoveryTicks = new int[3];
        enum Recovery { AVAILABLE, BOOST, USED }
        Recovery recovery = Recovery.AVAILABLE;

        String watchdog() {
            if (moving) return "RUNNING";
            return watching ? "CHECKING" : "RAMP";
        }

        Turn(double magnitudeRadians) {
            this(magnitudeRadians, false);
        }

        /** Cross has already verified standstill and consistent fresh camera observations. */
        static Turn forVision(long now, int[] ticks, double heading, double bearing) {
            Turn result = new Turn(Math.min(Math.abs(bearing), Math.toRadians(22)), true);
            result.step(now, ticks, heading, 0);
            if (!result.done) result.begin(now, bearing > 0 ? 1 : -1);
            return result;
        }

        WheelSpeeds followBearing(long now, int[] ticks, double heading, double bearing) {
            // A frame may stop the IMU leg early, but cannot reverse it in flight.
            visualStop = sign * bearing <= Vision.AIM_TOLERANCE_RADIANS;
            return step(now, ticks, heading, sign);
        }

        private Turn(double magnitudeRadians, boolean vision) {
            super(vision);
            if (!(magnitudeRadians > 0 && magnitudeRadians <= Math.PI))
                throw new IllegalArgumentException("Turn magnitude must be in (0, pi]");
            angle = magnitudeRadians;
        }

        @Override
        WheelSpeeds control(long now, double dt) {
            double remaining = angle - sign * turn;
            if (now - start >= (angle > Math.PI / 2 ? 8_000_000_000L : 6_000_000_000L)) return end("Turn timeout");
            if (sign * turn < -.07 || remaining < -.18) return end("Turn direction or overshoot");
            int missing = -1;
            boolean wheelResponse = false;
            for (int i = 0; i < travel.length; i++) {
                int direction = i == 1 ? sign : -sign;
                if (direction * travel[i] < -reverseLimit) return end("Reversed encoder " + i);
                int advance = direction * (travel[i] - checkpoint[i]);
                if (allowScrub && trimSign == 0 && !braking && advance < -reverseLimit) return end("Reversed encoder " + i);
                if (advance < 2) missing = i;
                if (direction * travel[i] > 12) wheelResponse = true;
            }
            if (trimSign != 0) {
                if (now - checkTime >= 500_000_000L) return end("Trim timeout");
                boolean inTolerance = Math.abs(remaining) <= TOLERANCE;
                // A small residual can enter tolerance before either progress threshold is met.
                boolean checkProgress = !inTolerance && now - checkTime >= 400_000_000L;
                double error = trimSign * (sign * angle - turn);
                double rate = Math.max(0, trimSign * angularRate);
                for (int i = 0; i < travel.length; i++) {
                    int delta = (i == 1 ? trimSign : -trimSign) * (travel[i] - checkpoint[i]);
                    if (delta < -5) return end("Reversed trim encoder " + i);
                    if (checkProgress && delta < 2) return end("Trim stall " + i);
                }
                double progress = trimSign * (turn - checkpointYaw);
                if (progress < -.01) return end("Wrong trim direction");
                if (checkProgress && progress < .01)
                    return end("No IMU trim response");
                if (inTolerance || error <= .035 + .05 * rate || rate > .35) {
                    trimSign = 0;
                    stillSince = now;
                    state = "Settling after trim";
                    demand = power = 0;
                    return WheelSpeeds.STOP;
                }
                demand = sign * trimSign * Math.min(.25, 4 * error);
                power = Math.min(.44, (now - checkTime) * 1.3e-9);
                return AutoDrive.mix(0, -trimSign * power);
            }
            boolean yawResponse = sign * (turn - checkpointYaw) >= .01;
            if (!moving) {
                if (now - start >= STARTUP_TIMEOUT_NS) return end("Turn startup timeout");
                // Give the ramp a chance to overcome friction. Start earlier on partial motion.
                if (!watching && (power >= .50 || yawResponse || wheelResponse)) {
                    watching = true;
                    checkTime = now;
                }
                if (yawResponse && missing < 0) {
                    moving = true;
                    // No accumulated speed demand while the chassis was stuck.
                    demand = Math.min(demand, Math.max(0, sign * angularRate));
                    checkpoint(now);
                } else if (watching && now - checkTime >= RESPONSE_NS) {
                    return end(!yawResponse ? "No IMU turn response" : "Stall or reversed encoder " + missing);
                }
            } else if (!braking && now - checkTime >= 400_000_000L) {
                if (!yawResponse) return end("No IMU turn response");
                if (missing >= 0) return end("Stall or reversed encoder " + missing);
                checkpoint(now);
            }

            // Predict coast from measured rate. Never latch zero outside the settling band.
            double rate = sign * angularRate;
            double forwardRate = Math.max(0, rate);
            double coast = .012 + .04 * forwardRate + forwardRate * forwardRate / 10;
            double stopBand = vision ? Math.toRadians(1.5) : TOLERANCE;
            if (!braking && (visualStop || remaining <= stopBand && (remaining <= coast || rate < .10))) {
                braking = true;
                if (recovery == Recovery.BOOST) recovery = Recovery.USED;
                stillSince = now;
                state = "Settling";
            }
            if (braking) {
                demand = power = 0;
                if (!moving) return end("Unverified turn response");
                if (now - stillSince >= 250_000_000L && Math.abs(rate) < .05) {
                    // Vision remeasures after standstill. Never run a blind trim against an old frame.
                    if (vision) return settle(true);
                    if (Math.abs(remaining) <= TOLERANCE) return settle(true);
                    if (trimmed || Math.abs(remaining) > Math.toRadians(6)) return settle(false);
                    trimmed = true;
                    trimSign = remaining > 0 ? sign : -sign;
                    checkpoint(now);
                    state = "Final trim";
                }
                return WheelSpeeds.STOP;
            }
            if (moving && recovery == Recovery.AVAILABLE) {
                if (remaining <= stopBand || sign * turn < (vision ? .01 : .07) || Math.abs(rate) >= .08) {
                    slowSince = -1;
                } else if (slowSince < 0) {
                    slowSince = now;
                } else if (now - slowSince >= 80_000_000L) {
                    recovery = Recovery.BOOST;
                    recoveryStart = now;
                    recoveryYaw = turn;
                    System.arraycopy(travel, 0, recoveryTicks, 0, travel.length);
                    state = "Friction recovery";
                }
            }
            // Do not reset the 400 ms IMU and individual encoder watchdogs for a retry.
            if (recovery == Recovery.BOOST) {
                boolean resumed = Math.abs(rate) >= .10 || Math.abs(turn - recoveryYaw) >= .006;
                for (int i = 0; i < travel.length; i++) {
                    int delta = (i == 1 ? sign : -sign) * (travel[i] - recoveryTicks[i]);
                    if (delta < -5) return end("Reversed encoder " + i);
                    if (delta >= 5) resumed = true;
                }
                if (resumed || remaining <= stopBand) {
                    recovery = Recovery.USED;
                    state = "Drive";
                } else if (now - recoveryStart >= RECOVERY_NS) {
                    return end("Friction recovery stalled");
                }
            }
            double desired = Math.min(1.05, Math.sqrt(2 * 1.5 * remaining));
            demand += Math.max(-1.5 * dt, Math.min(1.8 * dt, desired - demand));
            // Ramp through static friction. Once motion is verified, immediately
            // remove breakaway torque and track rate, even for short camera turns.
            double effort = TURN_MAX_POWER;
            double rise = power >= .5 ? 1.5 : 1;
            if (moving || wheelResponse || yawResponse) {
                rise = 1;
                double error = demand - rate;
                // Build load compensation only for sustained slow progress.
                // Discard it on approach, rate recovery or a watchdog boost.
                if (!moving || remaining < .3 || rate >= .7 * desired || recovery != Recovery.AVAILABLE)
                    load = 0;
                else load = Math.min(.6, load + dt * Math.max(0, error));
                effort = .27 + .12 * demand + .20 * error + load;
                if (recovery == Recovery.BOOST) {
                    effort += 4 * (now - recoveryStart) * 1e-9;
                    rise = 4;
                }
            }
            // Braking overrides all friction assistance. Never slew down through
            // an obsolete high command after breakaway or a recovery response.
            double cap = Math.max(0, TURN_MAX_POWER - .60 * Math.max(0, forwardRate - desired));
            if (remaining <= coast) cap = 0;
            power = now == start ? 0 : Math.max(0, Math.min(cap, Math.min(effort, power + rise * dt)));
            return AutoDrive.mix(0, -sign * power);
        }

        private void checkpoint(long now) {
            checkpointYaw = turn;
            System.arraycopy(travel, 0, checkpoint, 0, travel.length);
            checkTime = now;
        }
    }
}
