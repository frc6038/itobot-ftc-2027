package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.auto.PathTest.TestCase.*;
import static org.junit.Assert.*;

import com.pedropathing.geometry.*;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.drive.*;
import org.firstinspires.ftc.teamcode.localization.Pose2d;
import org.junit.Test;

public class PathTrackerTest {
    Calibration c = OdometryTest.fixture();

    private double velocity(double power) {
        return power * (power < 0 ? c.reverseMps : c.forwardMps) / c.pathPower;
    }

    @Test
    public void allCasesConvergeFromQuantizedEncoderAndWrappedImuFeedback() {
        for (PathTest.TestCase which : PathTest.TestCase.values()) {
            PathTest.Trial trial = new PathTest.Trial(c, which, 0);
            double l = 0, r = 0, angle = 0, progress = 0, prevL = 0, prevR = 0;
            int leg = 0;
            for (int i = 0; i <= 1450 && !trial.finished; i++) {
                int a = (int) Math.round(l * 1000), b = (int) Math.round(r * 1000);
                trial.tick(
                        i * 20000000L,
                        Math.atan2(Math.sin(angle), Math.cos(angle)),
                        new int[] {a, b, a});
                if (trial.leg != leg) {
                    progress = 0;
                    leg = trial.leg;
                }
                assertTrue(trial.tracker.progress >= progress);
                progress = trial.tracker.progress;
                WheelSpeeds w = trial.output;
                AutoDrive.check(w);
                double vl = velocity(w.frontLeft), vr = velocity(w.frontRight);
                assertTrue(
                        Math.max(Math.abs(w.frontLeft), Math.abs(w.frontRight))
                                <= c.pathPower + 1e-9);
                if (!trial.finished) {
                    checkSlew(prevL, vl);
                    checkSlew(prevR, vr);
                }
                prevL = vl;
                prevR = vr;
                l += vl * .02;
                r += vr * .02;
                angle += (vr - vl) * .02 / c.trackMeters;
            }
            Pose2d p = trial.pose.getPose();
            assertEquals(
                    which + " " + p.xMeters + " " + p.yMeters + " " + p.headingRadians,
                    "Settled",
                    trial.reason);
            assertSame(WheelSpeeds.STOP, trial.output);
            if (which == MULTI) assertEquals(1, leg);
            if (which == REVERSE) assertEquals(-1, p.yMeters, .01);
            if (which == FORWARD) assertEquals(1, p.yMeters, .01);
            if (which == REVERSE_CURVE) assertEquals(-.6, p.xMeters, .01);
            if (which == CURVE) assertEquals(.6, p.xMeters, .01);
            if (which == FINAL_HEADING) assertEquals(0, p.headingRadians, c.headingTolerance);
        }
    }

    void checkSlew(double old, double next) {
        assertTrue(
                Math.abs(next - old)
                        <= .02 * (Math.abs(next) > Math.abs(old) ? c.accel : c.decel) + 1e-8);
    }

    static Path line() {
        return new Path(new BezierLine(new Pose(0, 0), new Pose(0, 1 / Route.IN)));
    }

    @Test
    public void correctCrossTrackWithRotationAndBoundLookahead() {
        EncoderPose pose = new EncoderPose(new Pose2d(.05, 0, Math.PI / 2), c);
        pose.sample(0, new int[3], 0);
        PathTracker tracker = new PathTracker(c, line(), false, Math.PI / 2, pose.getPose(), 0);
        assertTrue(tracker.speedLimit(5, 1) < tracker.speedLimit(0, 1));
        assertEquals(0, PathTracker.curvature(0, 0), 0);
        assertEquals(2, PathTracker.curvature(.25, .25), 0);
        for (int i = 1; i <= 20; i++) tracker.update(i * 20000000L, pose);
        assertTrue(tracker.output.frontRight > tracker.output.frontLeft);
        assertEquals(.05, tracker.crossTrack, 1e-8);
        assertEquals(c.lookaheadMeters, tracker.targetY, 1e-8);
        PedroBridge path = new PedroBridge(line());
        path.project(0, 0, 20);
        assertEquals(1, path.targetY, 1e-8);
        path.project(0, 1, .1);
        assertTrue(path.distance < .2);
    }

    @Test
    public void overshootingEndpointCannotTriggerBlindTurnaround() {
        PathTest.Trial trial = new PathTest.Trial(c, FORWARD, 0);
        for (int i = 0; i <= 9; i++)
            trial.tick(i * 100000000L, 0, new int[] {100 * i, 100 * i, 100 * i});
        trial.tick(1000000000L, 0, new int[] {1030, 1030, 1030});
        assertEquals("Endpoint overshoot", trial.reason);
        assertSame(WheelSpeeds.STOP, trial.output);
    }

    @Test
    public void calibrationDeviationTimeoutAndStop() {
        assertTrue(new PathTest.Trial(new Calibration(), FORWARD, 0).finished);
        c.trackMeters = Double.NaN;
        assertFalse(c.pathReady());
        c = OdometryTest.fixture();
        for (int k = 0; k < 4; k++) {
            PathTest.Trial t = new PathTest.Trial(c, FORWARD, 0);
            t.tick(0, 0, new int[3]);
            t.tick(20000000, 0, new int[3]);
            assertTrue(t.output.frontLeft > 0);
            if (k == 0) t.tick(12000000000L, 0, new int[3]);
            if (k == 1) t.end("STOP");
            if (k == 2) t.tick(40000000, Double.NaN, new int[3]);
            if (k == 3) t.tick(120000000, 0, new int[] {-400, -400, -400});
            assertTrue(t.finished);
            assertNotEquals("Settled", t.reason);
            assertSame(WheelSpeeds.STOP, t.output);
            assertSame(WheelSpeeds.STOP, t.tracker.output);
        }
    }
}
