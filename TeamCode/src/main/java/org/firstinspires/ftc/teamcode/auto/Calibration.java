package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.auto.Mission.Stage.*;

import static java.lang.Double.NaN;

import com.pedropathing.follower.FollowerConstants;

import java.util.EnumMap;

/** Edit only from recorded trials. Distances in inches unless explicitly marked. Times in ms. */
final class Calibration {
    enum Profile {
        DRIVE_ENCODER_IMU_VISION,
        IMU_VISION_TIMED
    }

    Profile profile = Profile.IMU_VISION_TIMED;
    boolean encodersVerified,
            timedVerified,
            pathTestApproved,
            flowerTestApproved,
            capacityLimited,
            exitVerified,
            directP6,
            directVerified,
            redCompetitionApproved,
            parkingVerified,
            aimVerified,
            deployDownVerified;
    double forwardMetersPerTick = NaN, lateralMetersPerTick = NaN, maxTicksPerSecond = NaN;
    double massKg = NaN, forwardIps = NaN, lateralIps = NaN, forwardDecel = NaN, lateralDecel = NaN;
    double aimOffsetRad = NaN, minRangeMeters = NaN, maxRangeMeters = NaN;
    double connectionIn = NaN, connectionRad = NaN, clearanceIn = NaN, amplitudeIn = NaN;
    // pulseMs is a single measured index, gapMs the minimum mechanical re-arm delay.
    long deployMs, retractMs, pulseMs, gapMs, parkMs, remainingCycleMs;
    // Diagnostic limits, not measured constants.
    long deadline = 29000;
    double positionTolerance = .35,
            headingTolerance = Math.toRadians(2),
            pathPower = .35,
            approach = .18,
            strafe = .12;
    int cycles = 2;
    // Isolated leg. Place at Route.startFor(...) before START.
    Mission.Stage testPath = P1;

    static final class Leg {
        final double right, forward;
        final long ms;

        Leg(double r, double f, long ms) {
            right = r;
            forward = f;
            this.ms = ms;
        }
    }

    // Body-frame commands for measured open-loop legs only. FACE is an IMU-only turn.
    final EnumMap<Mission.Stage, Leg> timed = new EnumMap<>(Mission.Stage.class);

    boolean encoder() {
        return profile == Profile.DRIVE_ENCODER_IMU_VISION;
    }

    static boolean positive(double v) {
        return v > 0 && Double.isFinite(v);
    }

    boolean mayArm(
            Mission.Mode mode,
            boolean shooterApproved,
            boolean liftApproved,
            boolean intakeEnabled) {
        return permitted(mode)
                && (mode == Mission.Mode.PATH || intakeEnabled)
                && (mode != Mission.Mode.COMPETITION && mode != Mission.Mode.PRELOAD
                        || shooterApproved)
                && (mode != Mission.Mode.COMPETITION && mode != Mission.Mode.FLOWER
                        || liftApproved);
    }

    boolean permitted(Mission.Mode mode) {
        if (mode == null
                || profile == null
                || deadline <= 0
                || deadline > 29000
                || !positive(positionTolerance)
                || !positive(headingTolerance)
                || headingTolerance >= Math.PI / 2
                || !positive(pathPower)
                || pathPower > 1) return false;
        if (mode == Mission.Mode.COMPETITION || mode == Mission.Mode.PRELOAD) {
            if (!aimVerified
                    || !Double.isFinite(aimOffsetRad)
                    || !positive(minRangeMeters)
                    || !positive(maxRangeMeters)
                    || maxRangeMeters <= minRangeMeters
                    || Math.abs(aimOffsetRad) >= Math.PI / 2
                    || pulseMs <= 0
                    || pulseMs >= FIRST.limit
                    || gapMs <= 0
                    || gapMs >= FIRST.limit
                    || shotWindowMs() >= Math.min(deadline, FIRST.limit)) return false;
            if (mode == Mission.Mode.PRELOAD) return true;
        }
        if (mode == Mission.Mode.PATH
                && (!pathTestApproved
                        || testPath == null
                        || testPath.owner != Mission.Owner.PATH_FOLLOWER
                        || directP6 && testPath == P5)) return false;
        if (mode == Mission.Mode.COMPETITION
                && (!encoder()
                        || !redCompetitionApproved
                        || !pathTestApproved
                        || !parkingVerified
                        || parkMs <= 0
                        || parkMs >= PARK.limit
                        || remainingCycleMs <= parkMs + deployMs + retractMs + shotWindowMs()
                        || remainingCycleMs >= deadline - shotWindowMs()
                        || (directP6 && !directVerified))) return false;
        if (mode != Mission.Mode.PATH
                && (!flowerTestApproved
                        || !capacityLimited
                        || !exitVerified
                        || !deployDownVerified
                        || deployMs <= 0
                        || deployMs >= DEPLOY.limit
                        || retractMs <= 0
                        || retractMs >= RETRACT.limit
                        || cycles < 0
                        || cycles > 2
                        || !positive(approach)
                        || approach > .25
                        || !positive(strafe)
                        || strafe > .15)) return false;
        if (encoder()) {
            if (!encodersVerified
                    || !positive(forwardMetersPerTick)
                    || !positive(lateralMetersPerTick)
                    || !positive(maxTicksPerSecond)) return false;
            if (mode != Mission.Mode.FLOWER
                    && (!positive(massKg)
                            || !positive(forwardIps)
                            || !positive(lateralIps)
                            || !positive(-forwardDecel)
                            || !positive(-lateralDecel)
                            || !positive(connectionIn)
                            || !positive(connectionRad)
                            || connectionRad >= Math.PI / 2)) return false;
            return mode == Mission.Mode.PATH
                    || positive(clearanceIn)
                            && clearanceIn <= Route.RED[2].getX() - Route.RED[3].getX()
                            && positionTolerance < clearanceIn
                            && positionTolerance
                                    >= Math.abs(Route.RED[2].getY() - Route.RED[3].getY())
                            && (cycles == 0
                                    || positive(amplitudeIn)
                                            && amplitudeIn + positionTolerance <= .02 / Route.IN
                                            && amplitudeIn > positionTolerance);
        }
        if (!timedVerified) return false;
        for (Mission.Stage s : Mission.Stage.values()) {
            if (s == FACE
                    || s.owner == Mission.Owner.IDLE
                    || s.owner == Mission.Owner.VISION_ALIGNMENT
                    || mode == Mission.Mode.PATH && s != testPath
                    || mode == Mission.Mode.FLOWER && s.owner == Mission.Owner.PATH_FOLLOWER
                    || s == P5 && directP6
                    || cycles == 0 && (s == LEFT || s == RIGHT || s == CENTER)) continue;
            Leg l = timed.get(s);
            if (l == null
                    || l.ms <= 0
                    || l.ms + 150 >= s.limit
                    || l.ms >= s.limit
                    || !positive(Math.abs(l.right) + Math.abs(l.forward))) return false;
            if (s.owner == Mission.Owner.LOCAL_MANEUVER) {
                if (s == APPROACH || s == RETREAT) {
                    if (l.right != 0
                            || Math.abs(l.forward) > approach
                            || (s == APPROACH ? l.forward <= 0 : l.forward >= 0)) return false;
                } else if (l.forward != 0
                        || Math.abs(l.right) > strafe
                        || (s == RIGHT ? l.right <= 0 : l.right >= 0)) return false;
            } else if (Math.abs(l.right) + Math.abs(l.forward) > pathPower) return false;
        }
        return true;
    }

    long shotWindowMs() {
        return Mission.MAX_POLLEN * pulseMs
                + (Mission.MAX_POLLEN - 1) * Math.max(gapMs, ShotLock.SETTLE_MS)
                + ShotLock.SETTLE_MS;
    }

    FollowerConstants follower() {
        return new FollowerConstants()
                .mass(massKg)
                .forwardZeroPowerAcceleration(forwardDecel)
                .lateralZeroPowerAcceleration(lateralDecel)
                // No automatic success on a stationary intermediate point. Mission owns timeouts.
                .stuckVelocity(0)
                .automaticHoldEnd(false);
    }
}
