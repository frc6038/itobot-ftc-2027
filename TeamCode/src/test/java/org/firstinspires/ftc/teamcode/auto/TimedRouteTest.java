package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.auto.TimedRoute.*;
import static org.firstinspires.ftc.teamcode.auto.TimedRoute.Phase.*;
import static org.junit.Assert.*;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import org.firstinspires.ftc.teamcode.drive.AutoDrive;
import org.firstinspires.ftc.teamcode.drive.DriveIO;
import org.firstinspires.ftc.teamcode.drive.WheelSpeeds;
import org.firstinspires.ftc.teamcode.math.AngleMath;
import org.firstinspires.ftc.teamcode.mechanisms.intake.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.mechanisms.shooter.ShooterSubsystemTest.Rig;
import org.firstinspires.ftc.teamcode.vision.TargetObservation;
import org.junit.Test;

/** Synthetic drive response, real Legacy subsystem with mock motors. */
public class TimedRouteTest {
    private static final long MS = 1_000_000L;
    private static final class Run {
        long now = 1000 * MS, spin, feed, depart, frameAge;
        final TimedRoute route = new TimedRoute(now);
        final Rig rig = Rig.configured();
        final IntakeSubsystem intake = new IntakeSubsystem(v -> {}, 1, .25, .1);
        final List<Phase> phases = new ArrayList<>();
        final int[] ticks = new int[3];
        double yaw = 2.5, bearing;
        String id = "RED SCORING";
        int starts;

        void step() {
            Phase before = route.phase;
            if (!phases.contains(before)) phases.add(before);
            WheelSpeeds w = route.wheels;
            now += 20 * MS;
            ticks[0] += (int)Math.round(w.frontLeft * 30);
            ticks[1] += (int)Math.round(w.frontRight * 30);
            ticks[2] = ticks[0] + (int)(now / MS / 20 % 3);
            yaw = AngleMath.normalizeRadians(yaw + (w.frontRight - w.frontLeft) * .013);
            double x = -Math.sin(bearing), y = Math.cos(bearing) - .12;
            TargetObservation raw = id == null ? TargetObservation.NONE : TargetObservation.camera(
                    id, Math.hypot(x, y), Math.atan2(-x, y), 0, now - frameAge, 80, x, y, 0, 0);
            if (before.spinning()) rig.sample((int)((now - spin) / MS), 0);
            route.step(now, ticks, yaw, raw);
            AutoDrive.check(route.wheels);
            if (before.spinning() && !route.phase.spinning())
                TimedAuto.stopAll(null, rig.shooter, intake);
            if (route.phase.spinning()) {
                assertSame(WheelSpeeds.STOP, route.wheels);
                if (before == AIM) {
                    spin = now;
                    assertEquals(1, ++starts);
                }
                if (before != route.phase) {
                    assertTrue(TimedAuto.applyScoring(before, route.phase, rig.shooter, intake));
                    route.scoringOutputStarted(now);
                }
                rig.assertSpinning();
                assertTrue(rig.shooter.autoStatus().contains("shooterLeft=0.9 shooterRight=0.9 "));
            } else rig.assertStopped();
            if (route.phase == FEED) {
                if (feed == 0) feed = now;
                assertTrue(now >= spin + 3000 * MS);
                assertEquals("RED SCORING", route.target.identity);
            }
            if (route.phase == DEPART && depart == 0) depart = now;
            rig.assertFeed(route.phase == FEED);
            assertEquals(route.phase == FEED ? 1 : 0, intake.getCommandedPower(), 0);
        }

        void until(Phase phase) {
            while (!route.done() && route.phase != phase) step();
            assertEquals(route.reason + " " + route.heading, phase, route.phase);
        }

        void parked() {
            until(COMPLETE);
            assertTrue(depart > 0 && route.elapsed(depart) <= CUTOFF_MS);
            assertTrue(route.elapsed(now) < DEADLINE_MS);
            assertSame(WheelSpeeds.STOP, route.wheels);
            assertTrue(phases.containsAll(Arrays.asList(DEPART, DRIVE_P2, CORNER, PARK)));
        }
    }

    @Test public void sequentialLegacyScoringAndReversePark() {
        Run r = new Run();
        r.parked();
        assertEquals(Arrays.asList(DRIVE_P1, REAR_TURN, AIM, SPINUP, FEED, DEPART, DRIVE_P2, CORNER, PARK), r.phases);
        assertEquals(1, r.starts);
        assertEquals(3000, (r.feed - r.spin) / MS);
        assertEquals(6000, (r.depart - r.feed) / MS);
        assertEquals(12000, PARK_MS);
        assertEquals(17000, CUTOFF_MS);
        assertTrue(DEPART.driveMs + DRIVE_P2.driveMs + CORNER.driveMs + PARK.driveMs
                + 3 * TURN_BRAKE_MS + 2 * LINE_BRAKE_MS < PARK_MS);
    }

    @Test public void phasePowersDirectionsAndTimedLines() {
        Run r = new Run();
        for (Phase p : new Phase[]{DRIVE_P1, REAR_TURN, DEPART, DRIVE_P2, CORNER, PARK}) {
            r.until(p);
            long start = r.now;
            double peak = 0;
            while (r.route.phase == p) {
                r.step();
                WheelSpeeds w = r.route.wheels;
                if (w.frontLeft == 0) continue;
                peak = Math.max(peak, Math.abs(w.frontLeft));
                assertTrue(Math.abs(w.frontLeft) <= Math.abs(p.power) + 1e-9);
                assertTrue(Math.abs(w.frontRight) <= Math.abs(p.power) + 1e-9);
                assertTrue(w.frontLeft * p.power * (p.turn() ? -1 : 1) > 0);
                assertTrue(w.frontRight * p.power > 0);
            }
            assertTrue(peak > .45);
            long duration = (r.now - start) / MS;
            if (!p.turn()) assertEquals(p.driveMs + LINE_BRAKE_MS, duration, 40);
            else assertTrue(duration <= p.driveMs + TURN_BRAKE_MS + 40);
        }
    }

    @Test public void latestThreeDegreeResidualAdvancesToAimWithoutTrim() {
        // Hub 1797716716528, selected elapsed ms / FL / FR / RL / continuous heading.
        // Interpolate sensor inputs from first powered sample. No motor commands replayed.
        double[][] samples = {
            {4599, 3072, 1679, 2961, 90.7081},
            {4920, 3066, 1681, 2955, 90.9356},
            {5273, 3058, 1689, 2950, 91.5301},
            {5596, 2973, 1768, 2908, 98.6496},
            {5938, 2807, 1932, 2828, 113.2226},
            {6274, 2655, 2079, 2754, 126.4715},
            {6601, 2511, 2224, 2681, 139.0799},
            {6932, 2371, 2370, 2612, 151.5099},
            {7251, 2234, 2514, 2551, 163.9262},
            {7585, 2089, 2669, 2484, 177.3221},
            {7901, 1957, 2811, 2420, 189.1982},
            {8231, 1805, 2958, 2346, 202.4342},
            {8558, 1666, 3109, 2280, 215.4747},
            {8866, 1535, 3262, 2222, 228.0459},
            {9176, 1407, 3400, 2165, 240.0124},
            {9505, 1272, 3558, 2108, 253.0412},
            {9819, 1181, 3670, 2078, 261.6940},
            {10153, 1134, 3734, 2063, 266.4118},
            {10488, 1124, 3750, 2063, 267.4524},
            {10792, 1124, 3749, 2063, 267.4463},
            {10906, 1124, 3749, 2062, 267.4610},
            {11240, 1124, 3749, 2063, 267.4508}
        };
        Run r = new Run();
        r.until(REAR_TURN);
        double[] first = samples[0];
        double yaw0 = r.yaw;
        r.route.heading = first[4];
        int[] ticks = new int[3];
        for (int i = 1; i < samples.length; i++) {
            double[] a = samples[i - 1], b = samples[i];
            int n = (int)Math.ceil((b[0] - a[0]) / 25);
            for (int k = 1; k <= n; k++) {
                double f = (double)k / n;
                for (int w = 0; w < 3; w++)
                    ticks[w] = r.ticks[w] + (int)Math.round(a[w+1] - first[w+1] + f * (b[w+1] - a[w+1]));
                long now = r.now + Math.round((a[0] - first[0] + f * (b[0] - a[0])) * MS);
                double yaw = yaw0 + Math.toRadians(a[4] - first[4] + f * (b[4] - a[4]));
                r.route.step(now, ticks, AngleMath.normalizeRadians(yaw), TargetObservation.NONE);
                assertFalse(r.route.reason, r.route.done());
            }
        }
        assertEquals(AIM, r.route.phase);
        assertEquals(3.11, REAR_TURN.heading - r.route.heading, .03);
        assertSame(WheelSpeeds.STOP, r.route.wheels);
    }

    @Test public void pulsesStartAtEffectivePowerAndWaitForPostBrakeCapture() {
        for (int sign : new int[]{1, -1}) {
            for (boolean near : new boolean[]{true, false}) {
                Run r = new Run();
                r.until(AIM);
                r.bearing = sign * (near ? .093 : Math.toRadians(19.9));
                for (int i = 0; i < (near ? 4 : 9); i++) {
                    r.step();
                    double power = sign * (near ? .55 : .85);
                    assertEquals(-power, r.route.wheels.frontLeft, 1e-9);
                    assertEquals(power, r.route.wheels.frontRight, 1e-9);
                }
                r.step();
                assertSame(WheelSpeeds.STOP, r.route.wheels);
                r.frameAge = 20 * MS;
                r.bearing = -sign * .09;
                for (int i = 0; i < 7; i++) {
                    r.step();
                    assertSame(WheelSpeeds.STOP, r.route.wheels);
                }
                r.step();
                assertEquals(sign * .55, r.route.wheels.frontLeft, 1e-9);
                assertEquals(0, r.starts);
            }
        }
    }

    @Test public void stationaryAimAtLoggedBearingTimesOutAndParks() {
        Run r = new Run();
        r.until(AIM);
        // Hub 1797717813830 ended near 0.093 rad. Simulate no movement at all.
        r.bearing = .093;
        long start = r.now;
        while (r.route.phase == AIM) {
            r.yaw -= (r.route.wheels.frontRight - r.route.wheels.frontLeft) * .013;
            r.ticks[0] -= (int)Math.round(r.route.wheels.frontLeft * 30);
            r.ticks[1] -= (int)Math.round(r.route.wheels.frontRight * 30);
            r.step();
        }
        assertEquals(AIM_MS, (r.now - start) / MS);
        assertEquals(0, r.starts);
        assertEquals(DEPART, r.route.phase);
        r.parked();
    }

    @Test public void isolatedEncoderWithoutProgressDoesNotBlockTimedLine() {
        Run r = new Run();
        while (r.route.phase == DRIVE_P1) {
            r.ticks[1] -= (int)Math.round(r.route.wheels.frontRight * 30);
            r.step();
        }
        assertEquals(REAR_TURN, r.route.phase);
        assertEquals(0, r.ticks[1]);
    }

    @Test public void correctedHorizontalAimBrakesBeforeSpinAndLatchesAlignment() {
        Run r = new Run();
        r.until(AIM);
        r.bearing = .13;
        for (int i = 0; i < 5; i++) r.step();
        assertTrue(r.route.wheels.frontLeft < 0 && r.route.wheels.frontRight > 0);
        assertEquals(1, r.route.target.rangeMeters, 1e-6);
        r.bearing = 0;
        r.step();
        assertSame(WheelSpeeds.STOP, r.route.wheels);
        assertEquals(0, r.starts);
        r.until(SPINUP);
        r.id = null;
        r.until(FEED);
        assertEquals(3000, (r.feed - r.spin) / MS);
        r.frameAge = 500 * MS;
        r.id = "RED AUDIENCE";
        r.bearing = .25;
        r.parked();
        assertEquals(6000, (r.depart - r.feed) / MS);
        assertEquals(1, r.starts);
    }

    @Test public void missingWrongOrStaleInitialTargetPreventsScoring() {
        for (int i = 0; i < 4; i++) {
            Run r = new Run();
            if (i == 0) r.id = null;
            if (i == 1) r.id = "RED AUDIENCE";
            if (i == 2) r.frameAge = 150 * MS;
            if (i == 3) r.bearing = .5;
            r.parked();
            assertEquals(0, r.feed);
            assertEquals(0, r.starts);
        }
    }

    @Test public void loggedStartAndLossTimingAllowsFullScoringBeforeCutoff() {
        Run r = new Run();
        r.id = null;
        r.until(AIM);
        while (r.route.elapsed(r.now) < 7420) r.step();
        r.now += 8 * MS;
        r.id = "RED SCORING";
        r.bearing = .03871169;
        r.step();
        assertEquals(7448, r.route.elapsed(r.spin));
        for (int i = 0; i < 25; i++) r.step();
        r.now += 2 * MS;
        r.id = null;
        r.step();
        assertEquals(7970, r.route.elapsed(r.now));
        assertEquals(SPINUP, r.route.phase);
        r.parked();
        assertEquals(1, r.starts);
        assertEquals(16448, r.route.elapsed(r.depart), 20);
        assertEquals(6000, (r.depart - r.feed) / MS);
    }

    @Test public void invalidImuDuringScoringStopsAllOutputs() {
        for (Phase phase : new Phase[]{SPINUP, FEED}) {
            Run r = new Run();
            r.until(phase);
            r.yaw = Double.NaN;
            r.step();
            assertEquals(ABORT, r.route.phase);
            assertSame(WheelSpeeds.STOP, r.route.wheels);
            r.rig.assertStopped();
        }
    }

    @Test public void chassisMotionStillCutsScoringWithoutCamera() {
        for (Phase phase : new Phase[]{SPINUP, FEED}) {
            Run r = new Run();
            r.until(phase);
            r.id = null;
            r.yaw += Math.toRadians(4);
            r.step();
            assertEquals(DEPART, r.route.phase);
            assertEquals("Chassis moved", r.route.reason);
            r.rig.assertStopped();
            r.parked();
        }
    }

    @Test public void lateLockCutsActiveFeedShortForPark() {
        Run r = new Run();
        r.id = null;
        r.until(AIM);
        for (int i = 0; i < 95; i++) r.step();
        r.id = "RED SCORING";
        r.until(FEED);
        r.parked();
        assertTrue(r.depart > r.feed);
        assertTrue(r.depart - r.feed < FEED_MS * MS);
        assertEquals("Park reserve", r.route.reason);
    }

    @Test public void lostTagDuringRightAimBrakesBeforeLeftDeparture() {
        Run r = new Run();
        r.until(AIM);
        r.bearing = -.15;
        for (int i = 0; i < 5; i++) r.step();
        assertTrue(r.route.wheels.frontLeft > 0);
        r.id = null;
        r.step();
        assertEquals(DEPART, r.route.phase);
        for (int i = 0; i < 12; i++) {
            r.step();
            assertSame(WheelSpeeds.STOP, r.route.wheels);
        }
        r.parked();
        assertEquals(0, r.starts);
    }

    @Test public void deadlineAndStopLatchAllOutputsOff() {
        for (Phase p : new Phase[]{DRIVE_P1, SPINUP, FEED, PARK}) {
            for (boolean deadline : new boolean[]{true, false}) {
                Run r = new Run();
                r.until(p);
                r.step();
                if (deadline) r.now += DEADLINE_MS * MS;
                else r.route.abort("FTC STOP");
                boolean[] stopped = {false};
                TimedAuto.stopAll(new DriveIO() {
                    public void setWheelSpeeds(WheelSpeeds w) { fail(); }
                    public void stop() { stopped[0] = true; }
                }, r.rig.shooter, r.intake);
                assertTrue(stopped[0]);
                r.step();
                r.step();
                assertEquals(ABORT, r.route.phase);
                assertEquals(deadline ? "Deadline" : "FTC STOP", r.route.reason);
                assertSame(WheelSpeeds.STOP, r.route.wheels);
                r.rig.assertStopped();
            }
        }
    }

    @Test public void driveSafetyRemainsFatal() {
        for (int i = 0; i < 5; i++) {
            Run r = new Run();
            r.step();
            if (i == 0) r.yaw = Double.NaN;
            if (i == 1) r.ticks[1] += 400;
            if (i == 2) r.now += 200 * MS;
            if (i == 3) r.yaw += 1;
            if (i == 4) {
                while (!r.route.done()) {
                    r.now += 20 * MS;
                    r.route.step(r.now, r.ticks, r.yaw, TargetObservation.NONE);
                }
                assertTrue(r.route.reason.contains("stalled"));
            }
            r.step();
            assertEquals(ABORT, r.route.phase);
            assertSame(WheelSpeeds.STOP, r.route.wheels);
        }
    }
}
