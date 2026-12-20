package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.auto.CompetitionVariant.*;
import static org.firstinspires.ftc.teamcode.auto.FieldRoute.*;
import static org.firstinspires.ftc.teamcode.auto.TimedRoute.Phase.*;
import static org.junit.Assert.*;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import java.nio.file.Files;
import java.nio.file.Paths;
import java.security.MessageDigest;
import java.util.*;
import org.firstinspires.ftc.teamcode.auto.TimedRoute.Phase;
import org.firstinspires.ftc.teamcode.drive.WheelSpeeds;
import org.firstinspires.ftc.teamcode.mechanisms.intake.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.mechanisms.shooter.ShooterSubsystemTest.Rig;
import org.firstinspires.ftc.teamcode.vision.TargetObservation;
import org.junit.Test;

public class CompetitionVariantTest {
    private static final long MS = 1_000_000;
    private static final double EPS = 1e-9;

    private String hash(String name) throws Exception {
        byte[] source = Files.readAllBytes(Paths.get(
                "src/main/java/org/firstinspires/ftc/teamcode/auto", name + ".java"));
        StringBuilder hex = new StringBuilder();
        for (byte b : MessageDigest.getInstance("SHA-256").digest(source))
            hex.append(String.format("%02x", b));
        return hex.toString();
    }

    @Test public void frozenSources() throws Exception {
        assertEquals("6b144a80c5a6749a8bdbe7ca915b9f54e4506d288f18c9c02049bab52f960472", hash("TimedAuto"));
        assertEquals("2dbe5767a1011ee69347bb5b2b4192641631e07725173cdef4da9e1f309524a1", hash("TimedRoute"));
    }

    @Test public void registrationsAndInitialCells() {
        Set<String> names = new HashSet<>();
        for (Class<?> entry : CompetitionTimedAuto.class.getClasses()) {
            Autonomous annotation = entry.getAnnotation(Autonomous.class);
            if (annotation != null) {
                assertEquals("Legacy Vision", annotation.group());
                assertTrue(annotation.name().startsWith("ITOBOT: LEGACY "));
                assertTrue(names.add(annotation.name()));
            }
        }
        assertEquals(8, names.size());
        for (Class<?> entry : RedDirectShoot.class.getClasses()) {
            Autonomous annotation = entry.getAnnotation(Autonomous.class);
            if (annotation != null) {
                assertEquals("Competition", annotation.group());
                assertTrue(names.add(annotation.name()));
            }
        }
        assertEquals(16, names.size());
        for (CompetitionVariant v : CompetitionVariant.values()) {
            assertTrue(names.contains(v.label));
            assertTrue(names.contains("ITOBOT: LEGACY " + v.name().replace('_', ' ')));
            assertTrue(v.enabled());
            assertEquals(!v.name().contains("PARK"), v.scoring);
        }
        assertEquals("RED AUDIENCE", RED_NORMAL.target);
        assertEquals("BLUE SCORING", BLUE_NORMAL.target);
        assertEquals("RED SCORING", RED_MIRROR.target);
        assertEquals("BLUE AUDIENCE", BLUE_MIRROR.target);
    }

    @Test public void geometryAndContinuousDrive() {
        assertEquals(85.076, X.x(58.924), EPS);
        assertEquals(7.7911, X.y(7.7911), EPS);
        assertEquals(58.924, Y.x(58.924), EPS);
        assertEquals(136.2089, Y.y(7.7911), EPS);
        assertEquals(133.0351, BOTH.x(10.9649), EPS);
        assertEquals(46.6731, BOTH.y(97.3269), EPS);
        assertEquals(-90.5613, X.heading(REAR_TURN.heading), EPS);
        assertEquals(-270.5613, Y.heading(REAR_TURN.heading), EPS);
        assertEquals(450.5613, BOTH.heading(REAR_TURN.heading), EPS);
        for (FieldRoute f : FieldRoute.values()) {
            assertEquals(58.7151, f.x(f.x(58.7151)), EPS);
            assertEquals(29.1077, f.y(f.y(29.1077)), EPS);
            for (Phase phase : new Phase[]{DRIVE_P1, REAR_TURN, DEPART, DRIVE_P2, CORNER, PARK}) {
                double h = phase.heading;
                assertEquals(h + (f == BOTH ? 360 : 0), f.heading(f.heading(h)), EPS);
                assertEquals(phase.turn() && (f == X || f == Y) ? -phase.power : phase.power,
                        f.power(phase), EPS);
            }
        }
    }

    private static TargetObservation frame(String id, double degrees, long now) {
        double x = -Math.sin(Math.toRadians(degrees)), y = Math.cos(Math.toRadians(degrees)) - .12;
        return TargetObservation.camera(id, Math.hypot(x, y), Math.atan2(-x, y), 0, now, 80, x, y, 0, 0);
    }

    private static class Run {
        long now = 1000 * MS;
        final VariantRoute r;
        final int[] ticks = new int[3];
        double yaw = 2.5;
        final List<Phase> phases = new ArrayList<>();
        Run(CompetitionVariant v) { r = new VariantRoute(v, now); }
        void step(String id, double bearing) {
            if (!phases.contains(r.phase)) phases.add(r.phase);
            now += 20 * MS;
            WheelSpeeds w = r.wheels;
            ticks[0] += (int)Math.round(w.frontLeft * 30);
            ticks[1] += (int)Math.round(w.frontRight * 30);
            ticks[2] = ticks[0];
            yaw = Math.IEEEremainder(yaw + (w.frontRight - w.frontLeft) * .013, 2 * Math.PI);
            r.step(now, ticks, yaw, id == null ? TargetObservation.NONE : frame(id, bearing, now));
        }
    }

    @Test public void goldenReplayIncludingPulsesAndLatchedFeed() {
        for (CompetitionVariant v : new CompetitionVariant[]{RED_NORMAL, BLUE_NORMAL}) {
            Run run = new Run(v);
            TimedRoute golden = new TimedRoute(run.now);
            int frames = 0;
            long spin = 0, feed = 0, depart = 0;
            while (!run.r.done()) {
                Phase before = golden.phase;
                double error = frames < 16 ? 10 : frames < 27 ? 4 : 0;
                if (before == AIM) frames++;
                run.step(before == AIM ? v.target : null, error);
                golden.step(run.now, run.ticks, run.yaw, before == AIM
                        ? frame("RED SCORING", error, run.now) : TargetObservation.NONE);
                assertEquals(golden.phase, run.r.phase);
                assertEquals(v.field.heading(golden.heading), run.r.heading, EPS);
                assertEquals(golden.wheels.frontLeft, run.r.wheels.frontLeft, EPS);
                assertEquals(golden.wheels.frontRight, run.r.wheels.frontRight, EPS);
                if (before != run.r.phase) {
                    if (run.r.phase == SPINUP) spin = run.now;
                    if (run.r.phase == FEED) feed = run.now;
                    if (run.r.phase == DEPART) depart = run.now;
                    if (run.r.phase.spinning()) {
                        golden.scoringOutputStarted(run.now);
                        run.r.scoringOutputStarted(run.now);
                    }
                }
            }
            assertEquals(run.r.reason, COMPLETE, run.r.phase);
            assertTrue(spin > 0);
            assertEquals(3000 * MS, feed - spin);
            assertEquals(6000 * MS, depart - feed);
        }
    }

    @Test public void opponentOrOtherCellCannotStartShooter() {
        for (CompetitionVariant v : new CompetitionVariant[]{RED_NORMAL, BLUE_NORMAL, RED_MIRROR, BLUE_MIRROR}) {
            for (String id : new String[]{"RED AUDIENCE","RED SCORING","BLUE AUDIENCE","BLUE SCORING"}) {
                if (id.equals(v.target)) continue;
                Run run = new Run(v);
                while (!run.r.done()) run.step(id, 0);
                assertEquals(COMPLETE, run.r.phase);
                assertTrue(run.phases.contains(AIM));
                assertFalse(run.phases.contains(SPINUP));
                assertFalse(run.phases.contains(FEED));
            }
        }
    }

    @Test public void parkOnlyNeverNeedsScoringHardware() {
        for (CompetitionVariant v : CompetitionVariant.values()) {
            if (v.scoring) continue;
            CompetitionTimedAuto.Scoring io = new CompetitionTimedAuto.Scoring();
            io.init(v, null);
            assertEquals("", io.unavailable);
            assertNull(io.camera);
            assertNull(io.shooter);
            assertNull(io.intakeIO);
            assertNull(io.intake);
            Run run = new Run(v);
            while (!run.r.done()) {
                run.step(null, 0);
                assertFalse(run.r.phase.spinning());
                assertNotEquals(AIM, run.r.phase);
            }
            assertEquals(COMPLETE, run.r.phase);
            assertEquals(Arrays.asList(DRIVE_P1, REAR_TURN, DEPART, DRIVE_P2, CORNER, PARK), run.phases);
            TimedAuto.stopAll(null, io.shooter, io.intake);
        }
    }

    @Test public void mirrorWithoutTargetReplaysParkCommandsExceptStationaryAimWait() {
        for (CompetitionVariant v : new CompetitionVariant[]{RED_MIRROR, BLUE_MIRROR}) {
            Run run = new Run(v);
            Run park = new Run(v == RED_MIRROR ? RED_PARK_MIRROR : BLUE_PARK_MIRROR);
            while (!run.r.done()) {
                run.step(null, 0);
                park.step(null, 0);
                while (run.r.phase == AIM) {
                    assertSame(WheelSpeeds.STOP, run.r.wheels);
                    run.step(null, 0);
                }
                assertEquals(park.r.phase, run.r.phase);
                assertEquals(park.r.heading, run.r.heading, EPS);
                assertEquals(park.r.wheels.frontLeft, run.r.wheels.frontLeft, EPS);
                assertEquals(park.r.wheels.frontRight, run.r.wheels.frontRight, EPS);
            }
            assertEquals(COMPLETE, run.r.phase);
            assertTrue(run.r.elapsed(run.now) < TimedRoute.DEADLINE_MS);
        }
    }

    @Test public void activeMirrorCellRequiresAlignmentThenLatchesFullV3Shot() {
        for (CompetitionVariant v : new CompetitionVariant[]{RED_MIRROR, BLUE_MIRROR}) {
            Run run = new Run(v);
            Rig rig = Rig.configured();
            IntakeSubsystem intake = new IntakeSubsystem(p -> {}, 1, .25, .1);
            long spin = 0, feed = 0, depart = 0;
            int frames = 0;
            while (!run.r.done()) {
                Phase before = run.r.phase;
                if (before.spinning()) rig.sample((int)((run.now+20*MS-spin)/MS), 0);
                run.step(before == AIM ? v.target : null, frames < 4 ? 4 : 0);
                if (before == AIM && ++frames <= 4) assertEquals(AIM, run.r.phase);
                if (before.spinning() && !run.r.phase.spinning())
                    TimedAuto.stopAll(null, rig.shooter, intake);
                if (before != run.r.phase && run.r.phase.spinning()) {
                    if (before == AIM) {
                        assertTrue(run.r.confirmMirrorStart(run.now));
                        spin = run.now;
                    } else feed = run.now;
                    assertTrue(TimedAuto.applyScoring(before, run.r.phase, rig.shooter, intake));
                    run.r.scoringOutputStarted(run.now);
                }
                if (run.r.phase.spinning()) {
                    assertSame(WheelSpeeds.STOP, run.r.wheels);
                    assertTrue(rig.shooter.autoStatus().contains("shooterLeft=0.9 shooterRight=0.9"));
                } else rig.assertStopped();
                rig.assertFeed(run.r.phase == FEED);
                assertEquals(run.r.phase == FEED ? 1 : 0, intake.getCommandedPower(), 0);
                if (run.r.phase == DEPART && depart == 0) depart = run.now;
            }
            assertEquals(COMPLETE, run.r.phase);
            assertTrue(spin > 0);
            assertEquals(3000*MS, feed-spin);
            assertEquals(6000*MS, depart-feed);
            assertTrue(run.r.elapsed(depart) <= TimedRoute.CUTOFF_MS);
        }
    }

    @Test public void mirrorRejectsLateAlignmentAndRechecksBudgetAtHardwareWrite() {
        for (long at : new long[]{7700, 7720}) {
            Run run = new Run(RED_MIRROR);
            while (!run.r.done() && run.r.elapsed(run.now) < at-20) run.step(null, 0);
            assertEquals(AIM, run.r.phase);
            run.step(RED_MIRROR.target, 0);
            if (at == 7700) {
                assertEquals(SPINUP, run.r.phase);
                assertFalse(run.r.confirmMirrorStart(run.now + MS));
            }
            assertEquals(DEPART, run.r.phase);
            while (!run.r.done()) run.step(null, 0);
            assertEquals(COMPLETE, run.r.phase);
            assertFalse(run.phases.contains(FEED));
        }
    }

    @Test public void staleAlignmentAtWriteSkipsMirrorShot() {
        Run run = new Run(BLUE_MIRROR);
        while (!run.r.done() && run.r.phase != AIM) run.step(null, 0);
        // First admissible frame is 60 ms old, then another 41 ms of hardware I/O.
        while (run.r.phase == AIM && run.r.elapsed(run.now) < 6900) run.step(null, 0);
        run.now += 20*MS;
        run.r.step(run.now, run.ticks, run.yaw, frame(BLUE_MIRROR.target, 0, run.now-60*MS));
        assertEquals(SPINUP, run.r.phase);
        run.now += 41*MS;
        assertFalse(run.r.confirmMirrorStart(run.now));
        assertEquals(DEPART, run.r.phase);
        while (!run.r.done()) run.step(null, 0);
        assertEquals(COMPLETE, run.r.phase);
    }

    @Test public void lostOrOffAxisMirrorCellSkipsShotAndParks() {
        for (double error : new double[]{5, 21}) {
            Run run = new Run(BLUE_MIRROR);
            while (!run.r.done() && run.r.phase != AIM) run.step(null, 0);
            run.step(BLUE_MIRROR.target, error);
            assertEquals(error <= 20, run.r.wheels.frontLeft != 0);
            while (!run.r.done()) run.step(null, 0);
            assertEquals(COMPLETE, run.r.phase);
            assertFalse(run.phases.contains(SPINUP));
        }
    }

    @Test public void correctedMirrorGeometryAndBudget() {
        for (CompetitionVariant v : new CompetitionVariant[]{RED_PARK_MIRROR, BLUE_PARK_MIRROR}) {
            VariantPath path = v.path;
            boolean blue = v == BLUE_PARK_MIRROR;
            assertEquals(blue ? 84 : 60, path.startX, EPS);
            assertEquals(blue ? 7.7911 : 136.2089, path.startY, EPS);
            assertEquals(blue ? 84.2089 : 59.7911, path.p1X, EPS);
            assertEquals(blue ? 29.1077 : 114.8923, path.p1Y, EPS);
            assertEquals(blue ? 111.3662 : 32.6338, path.p2X, EPS);
            assertEquals(blue ? 41.4057 : 102.5943, path.p2Y, EPS);
            assertEquals(blue ? 133.0351 : 10.9649, path.parkX, EPS);
            assertEquals(blue ? 46.6731 : 97.3269, path.parkY, EPS);
            assertEquals(.56641814, Math.hypot(path.parkX-path.p2X, path.parkY-path.p2Y)*.0254, 1e-8);
            assertEquals(blue ? -155.636926 : -335.636926, path.heading(DEPART), 1e-6);
            assertEquals(path.heading(DEPART), path.heading(DRIVE_P2), EPS);
            assertEquals(blue ? -166.337215 : -346.337215, path.heading(CORNER), 1e-6);
            assertEquals(path.heading(CORNER), path.heading(PARK), EPS);
            assertEquals(-10.700289, path.heading(CORNER)-path.heading(DEPART), 1e-6);
            assertEquals(1520, path.driveMs(DRIVE_P2));
            assertEquals(1080, path.driveMs(PARK));
            int budget = 0;
            Run run = new Run(v);
            long start = run.now;
            for (Phase phase : new Phase[]{DRIVE_P1, REAR_TURN, DEPART, DRIVE_P2, CORNER, PARK}) {
                budget += path.driveMs(phase) + (phase.turn() ? TimedRoute.TURN_BRAKE_MS : TimedRoute.LINE_BRAKE_MS);
                assertEquals(run.r.reason, phase, run.r.phase);
                long since = run.now;
                boolean powered = false;
                while (run.r.phase == phase) {
                    run.step(null, 0);
                    WheelSpeeds w = run.r.wheels;
                    if (w.frontRight == 0) continue;
                    powered = true;
                    assertEquals(phase == DRIVE_P1, w.frontRight > 0);
                    assertEquals(phase.turn(), w.frontLeft * w.frontRight < 0);
                    assertTrue(Math.abs(w.frontRight) <= Math.abs(phase.power) + EPS);
                }
                assertTrue(powered);
                if (!phase.turn())
                    assertEquals(path.driveMs(phase)+TimedRoute.LINE_BRAKE_MS, (run.now-since)/MS, 40);
            }
            assertEquals(17820, budget);
            assertEquals(COMPLETE, run.r.phase);
            assertTrue(run.now-start < TimedRoute.DEADLINE_MS*MS);
        }
    }

    @Test public void missedMirrorCornerAndSensorFailureCannotStartPark() {
        Run r = new Run(RED_PARK_MIRROR);
        while (!r.r.done() && r.r.phase != CORNER) r.step(null, 0);
        assertEquals(CORNER, r.r.phase);
        while (!r.r.done() && r.r.phase == CORNER) {
            r.now += 20*MS;
            // A slow response clears the stall check but misses the short turn.
            if (r.r.wheels.frontLeft > 0) {
                r.yaw -= Math.toRadians(.025);
                r.ticks[0] = ++r.ticks[2];
                r.ticks[1]--;
            }
            r.r.step(r.now, r.ticks, r.yaw, TargetObservation.NONE);
        }
        assertEquals("Unsafe turn heading", r.r.reason);
        assertEquals(ABORT, r.r.phase);
        assertSame(WheelSpeeds.STOP, r.r.wheels);
        Run blue = new Run(BLUE_PARK_MIRROR);
        blue.step(null, 0);
        blue.r.step(blue.now+20*MS, blue.ticks, Double.NaN, TargetObservation.NONE);
        assertEquals(ABORT, blue.r.phase);
        assertSame(WheelSpeeds.STOP, blue.r.wheels);
    }

    @Test public void stopAndDeadlineLatch() {
        for (CompetitionVariant v : new CompetitionVariant[]{RED_MIRROR, BLUE_MIRROR, RED_PARK_MIRROR, BLUE_PARK_MIRROR, BLUE_PARK}) {
            checkTermination(v, true);
            checkTermination(v, false);
        }
    }

    private void checkTermination(CompetitionVariant v, boolean stop) {
        Run run = new Run(v);
        run.step(null, 0);
        assertTrue(run.r.wheels.frontLeft > 0);
        if (stop) run.r.abort("FTC STOP");
        else run.r.step(30000 * MS, run.ticks, run.yaw, TargetObservation.NONE);
        run.step(null, 0);
        assertEquals(stop ? "FTC STOP" : "Deadline", run.r.reason);
        assertEquals(ABORT, run.r.phase);
        assertSame(WheelSpeeds.STOP, run.r.wheels);
    }
}
