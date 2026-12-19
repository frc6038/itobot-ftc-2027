package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.vision.VisionPortal.CameraState.*;
import static org.junit.Assert.*;

import org.firstinspires.ftc.teamcode.drive.WheelSpeeds;
import org.firstinspires.ftc.teamcode.vision.TargetObservation;
import org.firstinspires.ftc.teamcode.vision.VisionMount;
import org.firstinspires.ftc.vision.VisionPortal.CameraState;
import org.junit.Test;

public class VisionCrossStartupTest {
    private static final long MS = 1_000_000L;

    private VisionCross waiting() {
        VisionCross c = new VisionCross(0, VisionCross.Frame.CAMERA,
                VisionMount.UNKNOWN, VisionMount.UNKNOWN, 0);
        c.startCameraWait(0);
        return c;
    }

    private WheelSpeeds step(VisionCross c, int ms, boolean held) {
        return c.step(ms * MS, new int[3], 0, TargetObservation.NONE, !held, held, false);
    }

    private VisionCross running() {
        VisionCross c = waiting();
        assertFalse(c.cameraReady(10*MS, OPENING_CAMERA_DEVICE, 0, 0));
        assertFalse(c.cameraReady(700*MS, CAMERA_DEVICE_READY, 0, 0));
        assertFalse(c.cameraReady(1100*MS, STARTING_STREAM, 0, 0));
        for (int t = 1120; t <= 1800; t += 20) {
            boolean ready = c.cameraReady(t*MS, STREAMING, 30, t*MS);
            assertEquals(t >= 1420, ready);
            assertSame(WheelSpeeds.STOP, step(c, t, true));
        }
        assertFalse(c.route.active);
        assertEquals(VisionCross.State.READY, c.state);
        // Controls held through camera startup never count as arming.
        assertSame(WheelSpeeds.STOP, step(c, 1820, false));
        step(c, 1840, true);
        assertTrue(step(c, 1860, true).frontLeft > 0);
        assertEquals(VisionCross.State.NAVIGATE, c.state);
        return c;
    }

    @Test
    public void delayedCameraNeedsFreshDeadmanEvenWhenNoTagsAreVisible() {
        VisionCross c = running();
        assertSame(WheelSpeeds.STOP, step(c, 1880, false));
        assertEquals("Operator abort", c.reason);
    }

    @Test
    public void flickerAndReusedFramesCannotSatisfyStableWindow() {
        VisionCross c = waiting();
        assertFalse(c.cameraReady(100*MS, STREAMING, 30, 100*MS));
        assertFalse(c.cameraReady(250*MS, STREAMING, 30, 250*MS));
        assertFalse(c.cameraReady(300*MS, STARTING_STREAM, 0, 0));
        assertFalse(c.cameraReady(400*MS, STREAMING, 30, 400*MS));
        assertFalse(c.cameraReady(600*MS, STREAMING, 30, 400*MS));
        assertFalse(c.cameraReady(700*MS, STREAMING, 30, 700*MS));
        assertFalse(c.cameraReady(850*MS, STREAMING, 30, 850*MS));
        assertTrue(c.cameraReady(1000*MS, STREAMING, 30, 1000*MS));
    }

    @Test
    public void timeoutSdkErrorsAndAbortRemainLatched() {
        for (CameraState state : new CameraState[]{ERROR, CAMERA_DEVICE_CLOSED, CLOSING_CAMERA_DEVICE}) {
            VisionCross c = waiting();
            assertFalse(c.cameraReady(10*MS, state, 0, 0));
            assertTrue(c.cameraFailed && c.reason.contains(state.name()));
            assertFalse(c.cameraReady(500*MS, STREAMING, 30, 500*MS));
            assertSame(WheelSpeeds.STOP, step(c, 550, true));
        }
        VisionCross c = waiting();
        assertFalse(c.cameraReady(5999*MS, STREAMING, 0, 5999*MS));
        assertFalse(c.done());
        assertFalse(c.cameraReady(6000*MS, STREAMING, 0, 6000*MS));
        assertTrue(c.reason.contains("timeout"));
        c = waiting();
        assertSame(WheelSpeeds.STOP, c.step(MS, null, Double.NaN, null, false, false, true));
        assertEquals("Operator abort", c.reason);
    }

    @Test
    public void streamLossOrFrozenFrameStopsActiveMotionAndNeverRestarts() {
        for (CameraState state : new CameraState[]{STREAMING, STOPPING_STREAM, ERROR}) {
            VisionCross c = running();
            assertFalse(c.cameraReady(2100*MS, state, 30, 1800*MS));
            assertTrue(c.cameraFailed);
            assertSame(WheelSpeeds.STOP, c.output);
            String reason = c.reason;
            assertFalse(c.cameraReady(2150*MS, STREAMING, 30, 2150*MS));
            assertSame(WheelSpeeds.STOP, step(c, 2150, true));
            assertEquals(reason, c.reason);
        }
    }

    @Test
    public void cameraWorkCannotMaskMotionLoopGap() {
        VisionCross c = running();
        assertTrue(c.cameraReady(1980*MS, STREAMING, 30, 1980*MS));
        assertSame(WheelSpeeds.STOP, step(c, 1980, true));
        assertTrue(c.reason.contains("Loop gap"));
    }
}
