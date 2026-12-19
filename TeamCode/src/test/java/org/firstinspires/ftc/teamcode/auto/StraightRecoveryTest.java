package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.auto.SafeMission.Stage.*;
import static org.junit.Assert.*;

import java.io.BufferedReader;
import java.io.IOException;
import java.io.InputStreamReader;
import java.nio.charset.StandardCharsets;
import org.firstinspires.ftc.teamcode.drive.AutoDrive;
import org.firstinspires.ftc.teamcode.drive.WheelSpeeds;
import org.firstinspires.ftc.teamcode.vision.TargetObservation;
import org.junit.Test;

public class StraightRecoveryTest {
    private static final double SCALE = .265 / 387.75;
    private static final long DT = 10_000_000L;
    private final int[] ticks = new int[3];
    private SafeMission mission;
    private long now;
    private double yaw;

    private void sample(long time, int[] enc, double angle) {
        now = time;
        yaw = angle;
        System.arraycopy(enc, 0, ticks, 0, 3);
        mission.step(now, ticks, yaw, TargetObservation.NONE, false, "");
        AutoDrive.check(mission.output);
    }

    private void advance(int delta) {
        for (int i = 0; i < 3; i++) ticks[i] += delta;
        sample(now + DT, ticks, yaw);
    }

    // DRIVE 1797705933995-ae2c7f0d-03ea-4bed-b928-26886a4914b3.
    // Keep all recorded samples. Interpolate only between the ~100 ms log rows
    // to exercise the controller without bypassing its 100 ms loop watchdog.
    private void replay(long delayMs) throws IOException {
        try (BufferedReader in = new BufferedReader(new InputStreamReader(
                getClass().getResourceAsStream("/safe-p1-5a1dc72.csv"), StandardCharsets.UTF_8))) {
            in.readLine();
            String row;
            while ((row = in.readLine()) != null) {
                String[] v = row.split(",");
                long time = Long.parseLong(v[0]);
                int[] enc = {Integer.parseInt(v[1]), Integer.parseInt(v[2]), Integer.parseInt(v[3])};
                double angle = Double.parseDouble(v[4]);
                if (mission == null) {
                    mission = new SafeMission(SCALE, time - (1710 + delayMs) * 1_000_000L);
                } else {
                    int[] mid = new int[3];
                    for (int j = 0; j < 3; j++)
                        mid[j] = ticks[j] + (int)Math.round(.5 * (enc[j] - ticks[j]));
                    sample((now + time) / 2, mid, (yaw + angle) / 2);
                }
                sample(time, enc, angle);
            }
        }
        assertEquals(.0931692397449601, mission.route.error, .0001);
        assertEquals(P1, mission.stage);
        assertSame(WheelSpeeds.STOP, mission.output);
    }

    private void resume() throws IOException {
        replay(0);
        double progress = mission.route.progress;
        for (int i = 0; i < 10 && mission.output == WheelSpeeds.STOP; i++) advance(0);
        assertEquals(P1, mission.stage);
        assertEquals(progress, mission.route.progress, 0);
        assertEquals(136.3, mission.route.signedLineTicks(), .2);
        assertTrue(mission.output.frontLeft > 0 && mission.output.frontRight > 0);
    }

    @Test public void recordedShortStopThenSimulatedRecoveryAndRearTurn() throws IOException {
        resume();
        // The physical log ends before recovery. Model static friction and coast
        // only for the continuation, with unchanged yaw and paired wheel motion.
        double x = 0, speed = 0, peak = 0;
        int pos = 0, stopped = 0;
        for (int i = 0; i < 300 && mission.stage == P1; i++) {
            WheelSpeeds w = mission.output;
            assertTrue(w.frontLeft >= 0 && w.frontRight >= 0);
            peak = Math.max(peak, Math.max(w.frontLeft, w.frontRight));
            assertTrue(peak <= .55);
            double power = (w.frontLeft + w.frontRight) / 2;
            double target = speed == 0 && power < .38 ? 0 : 1675 * Math.max(0, power - .1);
            speed += Math.max(-22.37, Math.min(22.37, target - speed));
            x += speed * .01;
            int next = (int)Math.round(x);
            stopped = next == pos && power == 0 ? stopped + 1 : 0;
            advance(next - pos);
            pos = next;
        }
        assertTrue(peak >= .38);
        assertTrue(stopped >= 25);
        assertEquals(mission.reason, REAR_TURN, mission.stage);
        assertTrue(mission.route.error <= 40 * SCALE);
        assertSame(WheelSpeeds.STOP, mission.output);
    }

    @Test public void overshootDoesNotCommandReverseOrStartPivot() throws IOException {
        replay(0);
        for (int i = 0; i < 18; i++) {
            advance(10);
            assertSame(WheelSpeeds.STOP, mission.output);
        }
        assertTrue(mission.route.signedLineTicks() < -40);
        for (int i = 0; i < 30; i++) advance(0);
        assertEquals(ABORT, mission.stage);
        assertEquals("Endpoint overshoot", mission.reason);
    }

    @Test public void stalledRecoveryUsesFreshPerWheelCheckpoints() throws IOException {
        resume();
        for (int i = 0; i < 41; i++) advance(0);
        assertEquals(ABORT, mission.stage);
        assertEquals("Stall or reversed encoder 0", mission.reason);
        assertSame(WheelSpeeds.STOP, mission.output);
    }

    @Test public void repeatedEarlyBrakesCannotExtendRecoveryIndefinitely() throws IOException {
        resume();
        for (int attempt = 0; attempt < 2; attempt++) {
            assertTrue(mission.output.frontLeft > 0);
            advance(22);
            assertSame(WheelSpeeds.STOP, mission.output);
            for (int i = 0; i < 26; i++) advance(0);
        }
        assertEquals(ABORT, mission.stage);
        assertEquals("Endpoint recovery limit", mission.reason);
    }

    @Test public void creepingWheelsCannotResetRecoveryTimeout() throws IOException {
        resume();
        for (int i = 0; i < 305; i++) advance(i % 10 == 0 ? 1 : 0);
        assertEquals(ABORT, mission.stage);
        assertEquals("Endpoint recovery timeout", mission.reason);
    }

    @Test public void originalDeadlineStillApplies() throws IOException {
        replay(25200);
        for (int i = 0; i < 20; i++) advance(0);
        assertEquals(ABORT, mission.stage);
        assertEquals("Deadline", mission.reason);
    }

    @Test public void wheelReversalAfterShortStopIsNotHiddenByPriorTravel() throws IOException {
        resume();
        ticks[2] -= 6;
        advance(0);
        assertEquals(ABORT, mission.stage);
        assertEquals("Reversed recovery encoder 2", mission.reason);
    }

    @Test public void recoveryTravelCannotExceedOriginalShortfallPlusTolerance() throws IOException {
        resume();
        for (int i = 0; i < 18; i++) advance(10);
        assertEquals(ABORT, mission.stage);
        assertEquals("Endpoint recovery travel limit", mission.reason);
        assertSame(WheelSpeeds.STOP, mission.output);
    }

    @Test public void earlyBrakeCannotHideFrozenRightEncoder() throws IOException {
        resume();
        // A fast left pair can trigger predictive braking before the 400 ms check.
        for (int i = 0; i < 3; i++) {
            ticks[0] += 22;
            ticks[2] += 22;
            advance(0);
        }
        assertSame(WheelSpeeds.STOP, mission.output);
        for (int i = 0; i < 30; i++) advance(0);
        assertEquals(ABORT, mission.stage);
        assertEquals("Recovery stall 1", mission.reason);
    }

    @Test public void point2AndParkKeepTheirOwnLegEndpoints() {
        for (SafeMission.Stage leg : new SafeMission.Stage[]{P2, PARK}) {
            SafeMissionTest.Run run = new SafeMissionTest.Run(.0008);
            run.until(leg);
            // Simulate a fast approach and abrupt loss of coast at first brake.
            while (run.m.stage == leg && run.m.route.remainingTicks() > 350) run.step();
            assertEquals(leg, run.m.stage);
            run.ticksPerStep = 0;
            run.dl = run.dr = 0;
            for (int i = 0; i < 30 && run.m.output != WheelSpeeds.STOP; i++) {
                run.l += run.m.route.direction * 15;
                run.r += run.m.route.direction * 15;
                run.step();
            }
            assertEquals(leg, run.m.stage);
            assertTrue(run.m.straightStatus(), run.m.straightStatus().contains("Settling"));
            assertTrue(run.m.route.signedLineTicks() > 40);
            // Short coast after braking keeps both relative legs inside the 200 tick recovery bound.
            run.l += run.m.route.direction * 10;
            run.r += run.m.route.direction * 10;
            run.step();
            assertTrue(run.m.route.signedLineTicks() <= 200);
            run.ticksPerStep = 20;
            for (int i = 0; i < 15; i++) run.step();
            assertTrue(run.m.straightStatus(), run.m.straightStatus().contains("Precision approach"));
            while (run.m.stage == leg) run.step();
            assertEquals(run.m.reason, leg == P2 ? CORNER : COMPLETE, run.m.stage);
            DryRoute route = run.m.route;
            int endpoint = leg == P2 ? 2 : 3;
            double dx = route.x - SafeMission.POINTS[endpoint].getX() * Route.IN;
            double dy = route.y - SafeMission.POINTS[endpoint].getY() * Route.IN;
            assertTrue(Math.hypot(dx, dy) <= 40 * route.scale);
        }
    }

    @Test public void recordedAccelerationReducesPowerBeforePersistentMismatchStopsDrive() {
        // Hub session 1797709937945. Interpolate between the recorded P1 rows
        // so the controller sees plausible sample spacing, not a 100+ ms loop gap.
        int[][] rows = {
            {313, 0, 0, 0}, {422, 0, 0, 0}, {530, 0, 0, 0}, {632, 0, 0, 0},
            {739, 6, 6, 5}, {849, 20, 20, 18}, {963, 79, 59, 53}, {1062, 155, 105, 90}
        };
        long start = 1_000_000_000L;
        mission = new SafeMission(SCALE, start);
        sample(start + 313_000_000L, new int[3], 0);
        double beforeSlip = 0, previous = 0;
        for (int i = 1; i < rows.length; i++) {
            int[] a = rows[i - 1], b = rows[i];
            for (int n = 1; n <= 6; n++) {
                int[] enc = new int[3];
                for (int k = 0; k < 3; k++)
                    enc[k] = a[k + 1] + (int)Math.round((b[k + 1] - a[k + 1]) * n / 6.0);
                long time = start + a[0] * 1_000_000L + (b[0] - a[0]) * 1_000_000L * n / 6;
                double dt = (time - now) * 1e-9;
                sample(time, enc, 0);
                double power = (mission.output.frontLeft + mission.output.frontRight) / 2;
                assertTrue(power <= previous + 1.4 * dt + 1e-9);
                assertTrue(Math.max(mission.output.frontLeft, mission.output.frontRight) <= .65);
                previous = power;
            }
            if (b[0] == 849) beforeSlip = previous;
            if (b[0] == 963) {
                assertEquals(P1, mission.stage);
                assertTrue(previous > 0 && previous < beforeSlip);
            }
        }
        assertEquals(ABORT, mission.stage);
        assertEquals("FL/RL mismatch", mission.reason);
        assertSame(WheelSpeeds.STOP, mission.output);
        assertEquals(1.0, MotionPrimitive.Turn.TURN_MAX_POWER, 0);
    }
}
