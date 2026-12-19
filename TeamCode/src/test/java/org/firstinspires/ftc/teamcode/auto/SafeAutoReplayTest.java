package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.auto.SafeMission.Stage.*;
import static org.firstinspires.ftc.teamcode.math.AngleMath.normalizeRadians;
import static org.junit.Assert.*;

import java.io.BufferedReader;
import java.io.IOException;
import java.io.InputStreamReader;
import java.nio.charset.StandardCharsets;
import org.firstinspires.ftc.teamcode.drive.AutoDrive;
import org.firstinspires.ftc.teamcode.vision.TargetObservation;
import org.junit.Test;

/** Hub session 1797711089977. No raw shaft or tag measurements were logged. */
public class SafeAutoReplayTest {
    private static final double SCALE = .265 / 387.75;
    private static final String FAULT = "Invalid/reversed right encoder";

    // Interpolate the ~110 ms log cadence inside the loop watchdog, including yaw wrap.
    private interface Sample {
        void accept(long time, int[] ticks, double yaw, boolean fault, boolean settling);
    }

    private void replay(String first, String end, Sample sample) throws IOException {
        try (BufferedReader in = new BufferedReader(new InputStreamReader(
                getClass().getResourceAsStream("/safe-e49738e.csv"), StandardCharsets.UTF_8))) {
            in.readLine();
            long start = 0, last = 0;
            int[] prior = new int[3];
            double angle = 0;
            String row;
            while ((row = in.readLine()) != null) {
                String[] v = row.split(",");
                if (last == 0 && !first.equals(v[1])) continue;
                long stamp = Long.parseLong(v[0]);
                if (last == 0) start = stamp - Long.parseLong(v[6]) * 1_000_000L;
                long now = stamp - start + 1_000_000_000L;
                int[] enc = {Integer.parseInt(v[2]), Integer.parseInt(v[3]), Integer.parseInt(v[4])};
                double yaw = Double.parseDouble(v[5]);
                if (last != 0) {
                    long loop = Long.parseLong(v[8]);
                    int count = (int)Math.round((now - last) / (double)loop);
                    for (int n = 1; n < count; n++) {
                        long t = last + (now - last) * n / count;
                        double fraction = (double)(t - last) / (now - last);
                        int[] mid = new int[3];
                        for (int i = 0; i < 3; i++)
                            mid[i] = prior[i] + (int)Math.round((enc[i] - prior[i]) * fraction);
                        sample.accept(t, mid, angle + normalizeRadians(yaw - angle) * fraction, false, false);
                    }
                }
                sample.accept(now, enc, yaw, "1".equals(v[7]), "1".equals(v[9]));
                last = now;
                prior = enc;
                angle = yaw;
                if (v[1].equals(end)) break;
            }
        }
    }

    @Test public void hubApproachThenSimulatedScoringOrShaftFailureAndReversePark() throws IOException {
        for (boolean replayFault : new boolean[]{true, false}) {
            SafeMissionTest.Run run = new SafeMissionTest.Run(SCALE);
            SafeMission m = run.m;
            replay("P1", "DEPART", (time, enc, yaw, fault, settling) -> {
                run.now = time;
                run.l = enc[0];
                run.r = enc[1];
                run.mismatch = enc[2] - enc[0];
                run.yaw = yaw;
                if (run.started < 0 && m.prepareShooter(time)) {
                    run.started = time;
                    m.shooterStarted(time);
                }
                if (fault && replayFault) run.fault = FAULT;
                // Sparse rows miss sub-frame peak velocity. Replay the recorded
                // brake command as input, leave all recovery decisions to the controller.
                if (settling) m.motion.braking = true;
                // Simulated healthy shaft uses a prior 3400 tps TeleOp readyMs.
                boolean ready = !replayFault && run.started >= 0 && time - run.started >= 1_326_000_000L;
                m.step(time, enc, yaw, TargetObservation.NONE, ready, run.fault);
                assertFalse(m.elapsed(time) + " " + m.reason, m.done());
                AutoDrive.check(m.output);
            });
            assertTrue(run.started > 0 && m.elapsed(run.started) < 4500);
            assertTrue(m.route.scrubSpreadM > 0);
            assertEquals(.698, m.route.y, .003);
            assertEquals(1.472, m.route.x, .003);
            // Departure commands now differ. Simulate subsequent sensor responses.
            if (!replayFault) {
                run.id = null;
                run.until(AIM);
                for (int i = 0; i < 50; i++) run.step();
                run.id = "RED SCORING";
            }
            run.until(DEPART);
            assertEquals(replayFault ? 0 : 4, m.attempts);
            if (replayFault) assertEquals(FAULT, m.reason);
            else {
                assertEquals(4, m.pulses);
                assertTrue(m.departureMs > 13000);
            }
            assertEquals(-1, m.route.direction);
            run.parked();
            assertTrue(m.elapsed(run.now) < SafeMission.BUDGET);
        }
    }

    @Test public void loggedDepartureScrubMovesTheOriginButNotTheDestination() throws IOException {
        DryRoute r = new DryRoute(SCALE);
        replay("P1", "REAR_TURN", (time, enc, yaw, fault, settling) -> r.sample(enc, yaw));
        r.monitorPivot(true);
        replay("REAR_TURN", "DEPART", (time, enc, yaw, fault, settling) -> r.sample(enc, yaw));
        double x = r.x, y = r.y;
        assertEquals(-28.77, Math.toDegrees(r.advance()), .1);
        assertEquals(x, r.x, 0);
        assertEquals(y, r.y, 0);
        // Replay even the old, longer pivot to check the post-turn line correction.
        r.monitorPivot(true);
        replay("DEPART", "P2", (time, enc, yaw, fault, settling) -> r.sample(enc, yaw));
        r.direction = 1;
        r.monitorPivot(false);
        assertEquals("", r.fault);
        assertEquals(1.447, r.x, .003);
        assertEquals(.680, r.y, .003);
        assertEquals(Math.hypot(32.6338 * Route.IN - r.x, 41.4057 * Route.IN - r.y),
                r.remainingTicks() * SCALE, 1e-8);
        assertEquals(148.97, Math.toDegrees(r.steering + r.heading), .1);
    }

    @Test public void recordedForwardP2ShortfallCanEnterPrecisionApproach() throws IOException {
        // Isolate the historical forward leg in its logged coordinate frame.
        // The new mission takes a different turn, so this is not its departure pose.
        DryRoute r = new DryRoute(SCALE);
        r.x = 1.49136354;
        r.y = .73933558;
        r.heading = 2.7450353838408423;
        r.advance();
        r.monitorPivot(false);
        MotionPrimitive.Straight straight = new MotionPrimitive.Straight(r);
        replay("P2", "", (time, enc, yaw, fault, settling) -> {
            if (settling) straight.braking = true;
            r.sample(enc, yaw);
            AutoDrive.check(straight.step(time, enc, r.heading, straight.ready ? 1 : 0));
        });
        assertEquals("", r.fault);
        assertEquals(123.91, r.signedLineTicks(), .2);
        assertTrue(Math.abs(r.steering) < Math.toRadians(10));
        // Extend the final stationary reading through the 250 ms settling check.
        for (long ms = 17405; ms < 17600; ms += 15)
            straight.step((1000 + ms) * 1_000_000L, new int[]{2710, 2652, 2800}, r.heading, 1);
        assertTrue(straight.state, straight.state.startsWith("Precision approach"));
    }
}
