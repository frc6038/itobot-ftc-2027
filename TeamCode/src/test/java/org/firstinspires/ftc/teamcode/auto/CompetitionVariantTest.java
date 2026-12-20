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
            if (annotation != null) assertTrue(names.add(annotation.name()));
        }
        assertEquals(8, names.size());
        for (CompetitionVariant v : CompetitionVariant.values()) {
            assertTrue(names.contains(v.label));
            assertEquals(!v.name().contains("MIRROR"), v.enabled());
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
        for (CompetitionVariant v : new CompetitionVariant[]{RED_NORMAL, BLUE_NORMAL}) {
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

    @Test public void noHardwareParkAndBlockedMirrors() {
        for (CompetitionVariant v : CompetitionVariant.values()) {
            if (v.enabled() && v.scoring) continue;
            CompetitionTimedAuto.Scoring io = new CompetitionTimedAuto.Scoring();
            io.init(v, null);
            assertEquals("", io.unavailable);
            assertNull(io.camera);
            assertNull(io.shooter);
            assertNull(io.intakeIO);
            assertNull(io.intake);
            Run run = new Run(v);
            if (!v.enabled()) {
                assertEquals(ABORT, run.r.phase);
                assertSame(WheelSpeeds.STOP, run.r.wheels);
                continue;
            }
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

    @Test public void stopAndDeadlineLatch() {
        for (boolean stop : new boolean[]{false, true}) {
            Run run = new Run(BLUE_PARK);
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
}
