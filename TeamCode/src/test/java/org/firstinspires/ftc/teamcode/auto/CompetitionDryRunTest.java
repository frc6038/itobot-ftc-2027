package org.firstinspires.ftc.teamcode.auto;

import static org.junit.Assert.*;
import static org.firstinspires.ftc.teamcode.auto.DryRoute.Segment.*;

import java.io.File;
import java.nio.file.Files;
import java.util.List;
import org.firstinspires.ftc.teamcode.drive.AutoDrive;
import org.firstinspires.ftc.teamcode.drive.WheelSpeeds;
import org.firstinspires.ftc.teamcode.vision.TargetObservation;
import org.firstinspires.ftc.teamcode.vision.VisionMount;
import org.firstinspires.ftc.vision.VisionPortal.CameraState;
import org.junit.Test;

public class CompetitionDryRunTest {
    static final long DT = 20_000_000L;
    static class Run {
        long now = DT;
        double l, r, yaw, dl, dr;
        final DryRoute dry;
        final VisionCross cross;
        boolean sawTag, sawP4, sawP5;
        double bearing;
        Run(DryRoute.Segment segment) {
            dry = new DryRoute(segment, 160, 400);
            cross = new VisionCross(0, VisionCross.Frame.CAMERA, VisionMount.UNKNOWN,
                    VisionMount.UNKNOWN, 0, dry);
            cross.startCameraWait(now);
        }

        WheelSpeeds step(boolean held, boolean moving) {
            now += DT;
            if (!cross.cameraReady(now, CameraState.STREAMING, 30, now)) return cross.output;
            int left = (int)Math.round(l);
            TargetObservation raw = TargetObservation.NONE;
            if (cross.state == VisionCross.State.ACQUIRE_APRILTAG || sawTag) {
                sawTag = true;
                double x = -Math.sin(bearing), y = Math.cos(bearing) - .12;
                raw = TargetObservation.camera("RED SCORING", Math.hypot(x, y), Math.atan2(-x, y),
                        0, now, 75, x, y, 0, 0);
            }
            sawP4 |= dry.path == 4;
            sawP5 |= dry.path == 5;
            WheelSpeeds w = cross.step(now, new int[]{left, (int)Math.round(r), left},
                    Math.atan2(Math.sin(yaw), Math.cos(yaw)), raw, !held, held, false);
            AutoDrive.check(w);
            assertTrue(Math.abs(w.frontLeft) <= .90 && Math.abs(w.frontRight) <= .90);
            if (moving) {
                dl += Math.max(-1, Math.min(1, w.frontLeft * 20 - dl));
                dr += Math.max(-1, Math.min(1, w.frontRight * 20 - dr));
                l += dl;
                r += dr;
                yaw += (dr - dl) / 1020;
            }
            return w;
        }
    }

    @Test public void realSegmentsFromStreamingThroughSettledStop() {
        for (DryRoute.Segment segment : DryRoute.Segment.values()) {
            Run run = new Run(segment);
            for (int i = 0; i < 1550 && !run.cross.done(); i++) run.step(i >= 35, true);
            assertEquals(segment + " P" + run.dry.path + " " + run.cross.reason + " h=" + run.dry.heading
                    + " e=" + run.dry.error + " progress=" + run.dry.progress,
                    VisionCross.State.COMPLETE, run.cross.state);
            assertSame(WheelSpeeds.STOP, run.cross.output);
            assertEquals(segment.align, run.sawTag);
            assertEquals(segment == P4_P5, run.sawP4 && run.sawP5);
            if (segment != MEASURE) {
                assertTrue(run.dry.error <= 40 * run.dry.scale);
                double goal = segment.align ? Route.shootingHeading(segment.last)
                        : Route.RED[segment.last].getHeading();
                assertTrue(Math.cos(run.dry.heading - goal) >= Math.cos(Math.toRadians(3)));
            }
        }
    }

    @Test public void p1HandoffNeedsFreshCorrectedFramesAndVerifiedBreakaway() {
        Run run = new Run(P1);
        for (int i = 0; i < 900 && !run.cross.route.done; i++) run.step(i >= 35, true);
        assertEquals(VisionCross.State.ACQUIRE_APRILTAG, run.cross.state);
        run.bearing = .11;
        for (int i = 0; i < 52; i++) run.step(true, false);
        assertTrue(run.cross.output.frontRight > .60);
        for (int i = 0; i < 9; i++) {
            run.l -= 5;
            run.r += 5;
            run.yaw += .012;
            run.bearing -= .012;
            assertTrue(Math.abs(run.step(true, false).frontRight) <= .55);
        }
        assertFalse(run.cross.done());
        for (int i = 0; i < 40; i++) assertSame(WheelSpeeds.STOP, run.step(true, false));
        assertEquals(run.cross.reason, VisionCross.State.COMPLETE, run.cross.state);
    }

    @Test public void invalidScaleAndUnverifiedConnectionsAreNotRunnable() {
        assertFalse(new DryRoute(P1, 0, 400).fault.isEmpty());
        assertFalse(new DryRoute(P1, 160, Double.NaN).fault.isEmpty());
        assertFalse(new DryRoute(P4_P5, 100, 440).fault.isEmpty());
        assertEquals(Route.RED[2].getX(), P4_P5.origin().getX(), 0);
        assertEquals(Math.PI, P4_P5.origin().getHeading(), 1e-9);
        assertSame(Route.RED[5], P6.origin());
        assertEquals(0, Route.RED[6].distanceFrom(PARK.origin()), 0);
        assertEquals(Route.shootingHeading(6), PARK.origin().getHeading(), 1e-8);
        assertTrue(Route.path(4, P4_P5.origin()).getPoint(.5).getX() > 24);
    }

    @Test public void abortLossAndStallStopTheOnlyOutput() {
        for (int test = 0; test < 4; test++) {
            Run run = new Run(P1);
            for (int i = 0; i < 55; i++) run.step(i >= 35, test != 2);
            assertTrue(run.cross.output.frontLeft > 0);
            if (test == 0) run.step(false, true);
            if (test == 1) run.cross.cameraReady(run.now + DT, CameraState.ERROR, 0, 0);
            if (test == 2) for (int i = 55; i < 100; i++) run.step(true, false);
            if (test == 3) {
                run.l += 200;
                run.step(true, true);
            }
            assertEquals(VisionCross.State.ABORT, run.cross.state);
            assertSame(WheelSpeeds.STOP, run.cross.output);
        }
    }

    @Test public void recordedPivotCannotAdvanceOnFalseForwardOdometry() {
        DryRoute d = new DryRoute(P4_P5, 160, 400);
        d.sample(new int[3], 0);
        MotionPrimitive pivot = d.next(new MotionPrimitive.Straight());
        assertTrue(pivot instanceof MotionPrimitive.Turn);
        // Sign mirrored for the right turn. 19:38:20 left pivot yields 199 apparent forward ticks.
        for (int i = 1; i <= 100; i++) {
            d.sample(new int[]{950*i/100, -1067*i/100, 388*i/100}, -1.52241*i/100);
        }
        assertNull(d.next(pivot));
        assertFalse(d.fault.isEmpty());
    }

    @Test public void dryRunHasNoMechanismOrCompetitionOwnerDependency() throws Exception {
        for (String name : new String[]{"CompetitionPathDryRun", "VisionCrossTest", "VisionCross",
                "DryRoute", "MotionSequence", "MotionPrimitive$Turn", "MotionPrimitive$Straight"}) {
            try (java.io.InputStream in = getClass().getResourceAsStream(name + ".class")) {
                assertNotNull(in);
                String pool = new java.util.Scanner(in, "ISO-8859-1").useDelimiter("\\A").next();
                for (String dependency : new String[]{"teamcode/mechanisms/", "teamcode/auto/AutoBase",
                        "teamcode/auto/ShotLock", "hardware/Servo", "hardware/DcMotor"})
                    assertFalse(name + " references " + dependency, pool.contains(dependency));
            }
        }
        for (Mission.Mode mode : new Mission.Mode[]{Mission.Mode.COMPETITION, Mission.Mode.FLOWER})
            assertFalse(new Calibration().mayArm(mode, true, true, true));
    }

    @Test public void storageFailureIsReportedAndDoesNotOverwriteFiles() throws Exception {
        File regular = File.createTempFile("not-a-dir", ".txt");
        AutoSession log = new AutoSession(regular, "test-build");
        log.finish("END");
        log.await(5000);
        assertNotNull(log.failure);
        assertEquals(0, regular.length());
        Files.delete(regular.toPath());
    }

    @Test public void terminalSurvivesFullQueueAndSeparateRuns() throws Exception {
        File dir = Files.createTempDirectory("itobot").toFile();
        for (int i = 0; i < 2; i++) {
            AutoSession log = new AutoSession(dir, "test-build");
            for (int j = 0; j < 5000; j++) log.offer("sample " + j);
            log.finish("ABORT camera lost");
            log.finish("duplicate");
            log.await(5000);
            assertNull(log.failure);
        }
        assertEquals(2, dir.listFiles().length);
        for (File f : dir.listFiles()) {
            List<String> lines = Files.readAllLines(f.toPath());
            assertTrue(lines.get(0).contains("test-build"));
            assertTrue(lines.size() <= 4098);
            assertTrue(lines.get(lines.size()-1).startsWith("ABORT camera lost dropped="));
            Files.delete(f.toPath());
        }
        Files.delete(dir.toPath());
    }
}
