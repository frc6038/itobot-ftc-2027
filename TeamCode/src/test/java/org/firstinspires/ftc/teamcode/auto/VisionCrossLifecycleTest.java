package org.firstinspires.ftc.teamcode.auto;

import static org.junit.Assert.*;

import org.firstinspires.ftc.teamcode.drive.AutoDrive;
import org.firstinspires.ftc.teamcode.drive.WheelSpeeds;
import org.firstinspires.ftc.teamcode.vision.TargetObservation;
import org.firstinspires.ftc.teamcode.vision.VisionMount;
import org.junit.Test;

public class VisionCrossLifecycleTest {
    private static final long DT = 20_000_000L;
    private static final VisionMount ZERO = VisionMount.ROBOT;

    private static TargetObservation tag(long time, double meters, double bearing) {
        // Simulate the new optical origin viewing a target specified in the old frame.
        double x = -meters * Math.sin(bearing);
        double y = meters * Math.cos(bearing) - .12;
        return TargetObservation.camera("RED SCORING", Math.hypot(x, y), Math.atan2(-x, y),
                .1, time, 70, x, y, 0, 0);
    }

    @Test
    public void planarMountsRotateTranslateAndPreserveFrame() {
        VisionMount cam = new VisionMount(.2, .1, Math.PI/6);
        VisionMount shooter = new VisionMount(.1, -.1, Math.PI/12);
        TargetObservation raw = VisionMount.previousCamera(tag(DT, 1, -Math.PI/6));
        TargetObservation t = cam.project(raw, shooter);
        assertEquals(Math.hypot(.9, -.2), t.rangeMeters, 1e-9);
        assertEquals(Math.atan2(-.2, .9) - Math.PI/12, t.bearingRadians, 1e-9);
        assertEquals(.1 + Math.PI/12, t.yawRadians, 1e-9);
        assertEquals(70, t.coveragePercent, 0);
        assertEquals(DT, t.timestampNanos);
        assertFalse(cam.project(tag(DT, 1, 0), ZERO).visible);
        assertFalse(cam.project(t, ZERO).visible);
        assertFalse(VisionMount.UNKNOWN.project(raw, ZERO).visible);
        assertFalse(ZERO.project(raw, new VisionMount(0, 0, Math.PI)).visible);
        assertFalse(ZERO.project(tag(DT, Double.NaN, 0), ZERO).visible);
        assertFalse(ZERO.project(VisionMount.previousCamera(tag(DT, .2, 0)), new VisionMount(-.4, 0, 0)).visible);
        assertTrue(new VisionCross(0, VisionCross.Frame.SHOOTER, ZERO, VisionMount.UNKNOWN, 0).done());
        assertTrue(new VisionCross(0, VisionCross.Frame.ROBOT, VisionMount.UNKNOWN, ZERO, 0).done());
    }

    private static final class Fixture {
        final VisionCross cross;
        long now = DT;
        double l, r, heading;

        Fixture(double range, double mountYaw) {
            cross = new VisionCross(0, VisionCross.Frame.ROBOT,
                    new VisionMount(0, 0, mountYaw), VisionMount.UNKNOWN, range);
            cross.startCameraWait(now);
            for (int i = 0; i < 16; i++) {
                now += DT;
                cross.cameraReady(now, org.firstinspires.ftc.vision.VisionPortal.CameraState.STREAMING,
                        30, now);
            }
            boolean approach = false;
            double dl = 0, dr = 0;
            for (int i = 0; i < 800; i++) {
                WheelSpeeds w = step(TargetObservation.NONE, i < 18, i >= 18, false);
                if (cross.state == VisionCross.State.APPROACH_TARGET_ZONE) approach = true;
                if (cross.state == VisionCross.State.ACQUIRE_APRILTAG) break;
                dl += Math.max(-1, Math.min(1, w.frontLeft * 20 - dl));
                dr += Math.max(-1, Math.min(1, w.frontRight * 20 - dr));
                l += dl;
                r += dr;
                heading += (dr - dl)/1020;
            }
            assertTrue(cross.reason, approach);
            assertEquals(cross.reason, VisionCross.State.ACQUIRE_APRILTAG, cross.state);
            assertSame(WheelSpeeds.STOP, cross.output);
        }

        WheelSpeeds step(TargetObservation t, boolean clear, boolean held, boolean abort) {
            int left = (int) Math.round(l);
            WheelSpeeds w = cross.step(now, new int[]{left, (int) Math.round(r), left},
                    heading, t, clear, held, abort);
            now += DT;
            AutoDrive.check(w);
            return w;
        }

        WheelSpeeds see(double range, double bearing) {
            return step(tag(now, range, bearing), false, true, false);
        }
    }

    @Test
    public void correctedBearingSteersAndLossImmediatelyLatchesStop() {
        Fixture f = new Fixture(0, .15);
        for (int i = 0; i < 14; i++) f.see(1, -.05);
        assertTrue(f.cross.output.frontLeft < 0);
        assertEquals(-f.cross.output.frontLeft, f.cross.output.frontRight, 0);
        assertSame(WheelSpeeds.STOP, f.step(TargetObservation.NONE, false, true, false));
        assertEquals(VisionCross.State.ABORT, f.cross.state);
        assertSame(WheelSpeeds.STOP, f.see(1, -.05));
    }

    @Test
    public void rangeApproachBothDirectionsAndAbort() {
        for (int sign : new int[]{1,-1}) {
            Fixture f = new Fixture(1, 0);
            for (int i = 0; i < 15; i++) f.see(1 + sign * .2, 0);
            assertTrue(f.cross.output.frontLeft * sign < 0);
            assertEquals(f.cross.output.frontLeft, f.cross.output.frontRight, 0);
            assertSame(WheelSpeeds.STOP, f.step(null, false, sign == 1, sign == 1));
            assertEquals("Operator abort", f.cross.reason);
        }
    }

    @Test
    public void requiresStillnessAndDistinctStableObservations() {
        Fixture f = new Fixture(0, 0);
        for (int i = 0; i < 18; i++) {
            f.l++;
            f.see(1, 0);
        }
        assertEquals(VisionCross.State.VERIFY_ALIGNMENT, f.cross.state);
        for (int i = 0; i < 25; i++) f.see(i%2 == 0 ? 1 : 1.12, 0);
        assertFalse(f.cross.done());
        for (int i = 0; i < 12; i++) f.see(1, 0);
        assertEquals(VisionCross.State.COMPLETE, f.cross.state);
        assertSame(WheelSpeeds.STOP, f.cross.output);
    }

    @Test
    public void wrongInvalidAndRepeatedFramesAbort() {
        for (int mode = 0; mode < 3; mode++) {
            Fixture f = new Fixture(0, 0);
            TargetObservation t = TargetObservation.camera(mode == 0 ? "RED AUDIENCE" : "RED SCORING",
                    mode == 1 ? Double.NaN : 1, 0, 0, f.now, 50, 0, 1, 0, 0);
            for (int i = 0; i < 10; i++) f.step(t, false, true, false);
            assertEquals(VisionCross.State.ABORT, f.cross.state);
            assertSame(WheelSpeeds.STOP, f.cross.output);
        }
    }

    @Test
    public void smallResidualGetsOneBoundedTrimThenMustSettle() {
        for (boolean stuck : new boolean[]{true,false}) {
            MotionPrimitive.Turn turn = new MotionPrimitive.Turn(Math.PI/2);
            double angle = 0;
            boolean trim = false;
            for (int i = 0; i < 200 && !turn.done; i++) {
                if (i > 16 && i <= 93) angle += .02;
                if (i > 93 && !trim) angle = 1.51616;
                int n = (int) Math.round(angle*500);
                WheelSpeeds w = turn.step(i*DT, new int[]{-n,n,-n}, angle, i < 16 ? 0 : 1);
                AutoDrive.check(w);
                if (turn.state.equals("Final trim")) {
                    trim = true;
                    assertTrue(w.frontRight >= 0 && w.frontRight <= .44);
                    if (!stuck && w.frontRight > .25) angle += .025;
                }
            }
            assertTrue(trim && turn.done);
            assertEquals(stuck ? "Trim stall 0" : "Settled", turn.state);
            assertEquals(!stuck, turn.settled);
        }
    }

    @Test
    public void turnThenApproachThenVerifyWithNewFrames() {
        Fixture f = new Fixture(1, .12);
        for (int i = 0; i < 15; i++) f.see(1.15, 0);
        assertTrue(f.cross.output.frontRight > 0);
        for (int i = 1; i <= 12; i++) {
            f.l -= 5;
            f.r += 5;
            f.heading += .01;
            f.see(1.15, -.01 * i);
        }
        assertSame(WheelSpeeds.STOP, f.cross.output);
        for (int i = 0; i < 25; i++) f.see(1.15, -.12);
        assertTrue(f.cross.output.frontLeft < 0);
        for (int i = 1; i <= 15; i++) {
            f.l -= 4;
            f.r -= 4;
            f.see(1.15 - .01 * i, -.12);
        }
        for (int i = 0; i < 25; i++) f.see(1, -.12);
        assertEquals(f.cross.reason, VisionCross.State.COMPLETE, f.cross.state);
        assertSame(WheelSpeeds.STOP, f.cross.output);
    }

    @Test
    public void missingTargetAndFrozenWheelsTimeOut() {
        Fixture missing = new Fixture(0, 0);
        for (int i = 0; i < 155; i++) missing.step(TargetObservation.NONE, false, true, false);
        assertEquals("Acquisition timeout", missing.cross.reason);
        Fixture stalled = new Fixture(0, 0);
        for (int i = 0; i < 48; i++) stalled.see(1, .1);
        assertTrue(stalled.cross.reason.startsWith("Stall"));
        assertSame(WheelSpeeds.STOP, stalled.cross.output);
    }

    @Test
    public void trimOvershootCannotTriggerAnotherCorrection() {
        MotionPrimitive.Turn turn = new MotionPrimitive.Turn(Math.PI/2);
        double angle = 0;
        boolean corrected = false;
        for (int i = 0; i < 200 && !turn.done; i++) {
            if (i > 16 && i <= 93) angle += .02;
            if (i > 93 && !corrected) angle = 1.51616;
            int n = (int) Math.round(angle * 450);
            WheelSpeeds w = turn.step(i*DT, new int[]{-n,n,-n}, angle, i < 16 ? 0 : 1);
            if (corrected) assertSame(WheelSpeeds.STOP, w);
            if (turn.state.equals("Final trim") && w.frontRight > .2) {
                corrected = true;
                angle = 1.626;
            }
        }
        assertTrue(corrected && turn.done && !turn.settled);
        assertEquals("Outside provisional tolerance", turn.state);
    }

    @Test
    public void rearCameraApproachDecreasesErrorAndNeverAddsHalfTurn() {
        Fixture f = new Fixture(1, 0);
        // The current camera reads exactly 1 m. Old origin reads 1.12 m, requiring reverse.
        for (int i = 0; i < 14; i++) {
            f.step(TargetObservation.camera("RED SCORING", 1, 0, 0, f.now, 90, 0, 1, 0, 0),
                    false, true, false);
        }
        assertEquals(1.12, f.cross.corrected.rangeMeters, 1e-9);
        assertEquals(0, f.cross.corrected.bearingRadians, 1e-9);
        double command = f.cross.output.frontLeft;
        assertEquals(command, f.cross.output.frontRight, 0);
        assertTrue(command < 0);
        double rearRangeAfterStep = 1.12 + command * .1;
        assertTrue(Math.abs(rearRangeAfterStep - 1) < .12);
    }
}
