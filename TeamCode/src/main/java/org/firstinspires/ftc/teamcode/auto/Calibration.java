package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.auto.Mission.Stage.*;

import static java.lang.Double.NaN;

/** Record only measured values. Competition coordinates are inches, tracker and odometry use SI. */
final class Calibration {
    enum Layout {
        THREE_WHEEL_IMU_RR_EXCLUDED(3),
        FOUR_WHEEL_IMU(4);
        final int count;

        Layout(int n) {
            count = n;
        }
    }

    Layout layout = Layout.THREE_WHEEL_IMU_RR_EXCLUDED;
    // Per-wheel multipliers are dimensionless. Keep unity unless independent trials justify
    // changes.
    final double[] scale = {1, 1, 1, 1};
    double forwardMetersPerTick = NaN, maxTicksPerSecond = NaN, trackMeters = NaN;
    double maxYawRate = NaN, maxPairMps = NaN, maxYawResidual = NaN, stallPower = NaN;
    double forwardMps = NaN, reverseMps = NaN, accel = NaN, decel = NaN;
    double lookaheadMeters = NaN, abortMeters = NaN, turnRate = NaN;
    boolean encodersVerified,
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
    double aimOffsetRad = NaN, minRangeMeters = NaN, maxRangeMeters = NaN;
    double connectionIn = NaN, connectionRad = NaN, clearanceIn = NaN;
    // pulseMs is a single measured index, gapMs the minimum mechanical re-arm delay.
    long rearTurnMs, deployMs, retractMs, pulseMs, gapMs, parkMs, remainingCycleMs;
    // Diagnostic limits, not measured constants.
    long deadline = 29000;
    double positionTolerance = .35,
            headingTolerance = Math.toRadians(2),
            pathPower = .2,
            approach = .18;
    boolean continuityVerified, sweptEnvelopesVerified, localizationVerified, rehearsalApproved;
    double pivotRadiusIn = NaN, freeRadiusP1In = NaN, freeRadiusP6In = NaN;
    boolean routeAccepted() {
        return layout == Layout.THREE_WHEEL_IMU_RR_EXCLUDED && continuityVerified
                && sweptEnvelopesVerified && localizationVerified && positive(pivotRadiusIn)
                && positive(freeRadiusP1In) && positive(freeRadiusP6In)
                && Math.min(freeRadiusP1In, freeRadiusP6In) > pivotRadiusIn + connectionIn;
    }
    // Legacy mission simulation only. Physical PathTest has its own local course selector.
    Mission.Stage testPath = P1;

    boolean odometryReady() {
        if (layout == null
                || !positive(forwardMetersPerTick)
                || !positive(maxTicksPerSecond)
                || !positive(trackMeters)
                || !positive(maxYawRate)
                || !positive(maxPairMps)
                || !positive(maxYawResidual)
                || !positive(stallPower)
                || stallPower > 1) return false;
        for (int i = 0; i < layout.count; i++) if (!positive(scale[i])) return false;
        return true;
    }

    boolean pathReady() {
        return odometryReady()
                && encodersVerified
                && pathTestApproved
                && positive(forwardMps)
                && positive(reverseMps)
                && positive(accel)
                && positive(decel)
                && positive(lookaheadMeters)
                && positive(abortMeters)
                && positive(turnRate)
                && turnRate < maxYawRate
                && positive(pathPower)
                && pathPower <= .35
                && stallPower < pathPower
                && positive(positionTolerance)
                && positionTolerance * Route.IN < lookaheadMeters
                && positionTolerance * Route.IN < abortMeters
                && positive(headingTolerance)
                && headingTolerance < Math.PI / 2
                && deadline > 0
                && deadline <= 29000;
    }

    static boolean positive(double v) {
        return v > 0 && Double.isFinite(v);
    }

    boolean mayArm(
            Mission.Mode mode,
            boolean shooterApproved,
            boolean liftApproved,
            boolean intakeEnabled) {
        // Drive rehearsal cannot authorize competition or mechanism hardware.
        if (mode == Mission.Mode.COMPETITION || mode == Mission.Mode.FLOWER) return false;
        if (mode == Mission.Mode.REHEARSAL) return rehearsalApproved && permitted(mode);
        return permitted(mode)
                && (mode == Mission.Mode.PATH || intakeEnabled)
                && (mode != Mission.Mode.COMPETITION && mode != Mission.Mode.PRELOAD
                        || shooterApproved)
                && (mode != Mission.Mode.COMPETITION && mode != Mission.Mode.FLOWER
                        || liftApproved);
    }

    boolean permitted(Mission.Mode mode) {
        if (mode == null
                || layout == null
                || deadline <= 0
                || deadline > 29000
                || !positive(positionTolerance)
                || !positive(headingTolerance)
                || headingTolerance >= Math.PI / 2
                || !positive(pathPower)
                || pathPower > 1) return false;
        boolean full = mode == Mission.Mode.COMPETITION || mode == Mission.Mode.REHEARSAL;
        if (full && !routeAccepted()) return false;
        if (full || mode == Mission.Mode.PRELOAD) {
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
        if (full
                && (!pathReady()
                        || mode == Mission.Mode.COMPETITION && !redCompetitionApproved
                        || !pathTestApproved
                        || !parkingVerified
                        || rearTurnMs <= 0 || rearTurnMs > ORIENT_SECOND.limit
                        || parkMs <= 0
                        || parkMs >= PARK.limit
                        || remainingCycleMs <= parkMs + rearTurnMs + deployMs + retractMs + shotWindowMs()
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
                        || !positive(approach)
                        || approach > .25)) return false;
        if (mode == Mission.Mode.PATH) return pathReady();
        if (!odometryReady() || !encodersVerified) return false;
        if (full
                && (!positive(connectionIn)
                        || !positive(connectionRad)
                        || connectionRad >= Math.PI / 2)) return false;
        return positive(clearanceIn)
                && clearanceIn <= Route.RED[2].getX() - Route.RED[3].getX()
                && positionTolerance < clearanceIn;
    }

    long shotWindowMs() {
        return Mission.MAX_POLLEN * pulseMs
                + (Mission.MAX_POLLEN - 1) * Math.max(gapMs, ShotLock.SETTLE_MS)
                + ShotLock.SETTLE_MS;
    }
}
