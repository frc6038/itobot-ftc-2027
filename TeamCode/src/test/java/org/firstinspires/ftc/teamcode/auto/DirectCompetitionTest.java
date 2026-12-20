package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.auto.TimedRoute.Phase.*;
import static org.junit.Assert.*;

import java.nio.ByteBuffer;
import java.util.zip.CRC32;
import org.firstinspires.ftc.teamcode.drive.DriveIO;
import org.firstinspires.ftc.teamcode.drive.WheelSpeeds;
import org.firstinspires.ftc.teamcode.mechanisms.intake.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.mechanisms.shooter.ShooterSubsystemTest.Rig;
import org.junit.Test;

public class DirectCompetitionTest {
    private long now;
    private int stops;
    private final DriveIO drive = new DriveIO() {
        public void stop() { stops++; }
        public void setWheelSpeeds(WheelSpeeds w) { fail("Unexpected direct drive write"); }
    };

    @Test public void acceptedTraceAndAllCompetitionRuns() {
        simulate(null); // Original fallback constructor
        for (CompetitionVariant v : CompetitionVariant.values()) simulate(v);
    }

    @Test public void parkStopAndDeadlineWithoutScoringHardware() {
        for (boolean deadline : new boolean[]{false, true}) {
            now = 1000000000L;
            RedDirectShoot.Run run = new RedDirectShoot.Run(CompetitionVariant.BLUE_MIRROR,
                    drive, null, null, () -> now);
            run.step(now, new int[3], 0, false);
            now += 20000000L;
            run.step(now, new int[3], 0, false);
            assertTrue(run.route.waiting());
            assertSame(WheelSpeeds.STOP, run.route.wheels);
            if (deadline) {
                now = 1000000000L + 29000000000L;
                run.step(now, new int[3], 0, false);
                assertEquals("Deadline", run.route.reason);
            }
            run.stop("FTC STOP");
            assertEquals(ABORT, run.route.phase);
            assertSame(WheelSpeeds.STOP, run.route.wheels);
        }
    }

    @Test public void mirrorBoundaryDoesNotConsumeRampOrSuspendSensorChecks() {
        long ms = 1_000_000L;
        int[] ticks = new int[3];
        VariantRoute r = VariantRoute.direct(CompetitionVariant.RED_PARK_MIRROR, ms);
        for (int t = 0; t < 8000; t += 20) r.stepDirect((t+1)*ms,ticks,0);
        r.stepDirect(8000*ms,ticks,0); // 7999 ms elapsed
        assertTrue(r.waiting());
        assertSame(WheelSpeeds.STOP,r.wheels);
        r.stepDirect(8031*ms,ticks,0);
        assertFalse(r.waiting());
        assertEquals(0,r.wheels.frontLeft,0);
        r.stepDirect(8051*ms,ticks,0);
        VariantRoute original = VariantRoute.direct(CompetitionVariant.RED_PARK_MIRROR,ms);
        original.stepDirect(ms,ticks,0);
        original.stepDirect(21*ms,ticks,1);
        assertEquals(ABORT,original.phase);
        assertEquals("Loop gap or IMU jump",original.reason);
        assertTrue(r.wheels.frontLeft < 0 && Math.abs(r.wheels.frontLeft) < .04);
        assertEquals(8050,r.elapsed(8051*ms));
        assertEquals(11520,DRIVE_P1.driveMs + DEPART.driveMs + r.path.driveMs(DRIVE_P2)
                + CORNER.driveMs + r.path.driveMs(PARK) + 3*TimedRoute.LINE_BRAKE_MS
                + 2*TimedRoute.TURN_BRAKE_MS);
        assertTrue(11520 + VariantRoute.MIRROR_DELAY_MS < TimedRoute.DEADLINE_MS);
    }

    private void simulate(CompetitionVariant selection) {
        stops = 0;
        CompetitionVariant v = selection == null ? CompetitionVariant.RED_NORMAL : selection;
        boolean score = v == CompetitionVariant.RED_NORMAL || v == CompetitionVariant.BLUE_NORMAL;
        boolean mirror = v.name().contains("MIRROR");
        assertEquals(score, v.directScoring());
        Rig rig = Rig.configured();
        IntakeSubsystem intake = new IntakeSubsystem(p -> {}, 1, .25, .1);
        now = 1000000000L;
        RedDirectShoot.Run run = selection == null
                ? new RedDirectShoot.Run(drive, rig.shooter, intake, () -> now)
                : new RedDirectShoot.Run(v, drive, score ? rig.shooter : null, score ? intake : null, () -> now);
        VariantRoute route = run.route;
        assertEquals(v.field.heading(270), route.heading, 0);
        assertEquals(score ? SPINUP : DRIVE_P1, route.phase);
        assertEquals(v.field.x(mirror ? 60 : 58.924), v.path.startX, 1e-8);
        assertEquals(v.field.y(7.7911), v.path.startY, 1e-8);
        boolean shortened = selection != null && !mirror;
        int parkMs = mirror ? 1080 : shortened ? 2200 : 2400;
        assertEquals(parkMs, route.path.driveMs(PARK));
        assertEquals(mirror ? 1080 : 2400, v.path.driveMs(PARK)); // Legacy Vision
        for (TimedRoute.Phase phase : TimedRoute.Phase.values()) {
            if (phase != PARK) assertEquals(v.path.driveMs(phase), route.path.driveMs(phase));
        }
        FieldRoute alliance = v.field.flipX ? FieldRoute.BOTH : FieldRoute.IDENTITY;
        assertEquals(alliance.x(shortened ? 13.03353007 : 10.9649), route.path.parkX, 1e-8);
        assertEquals(alliance.y(shortened ? 91.98836062 : 97.3269), route.path.parkY, 1e-8);
        int parkStart = -1;
        boolean departed = false, cornered = false;
        int[] ticks = new int[3];
        double yaw = 3;
        CRC32 trace = new CRC32();
        for (int t = 0; t <= 29000; t += 20, now += 20000000L) {
            rig.sample(t, Double.NaN);
            run.step(now, ticks, yaw, true);
            WheelSpeeds w = route.wheels;
            if (score && t < 9000) {
                assertSame(WheelSpeeds.STOP, w);
                assertEquals(t < 3000 ? SPINUP : FEED, route.phase);
                rig.assertShooterPower(.90);
                rig.assertFeed(t >= 3000);
                assertEquals(t >= 3000 ? 1 : 0, intake.getCommandedPower(), 0);
            } else {
                rig.assertStopped();
                assertEquals(0, intake.getCommandedPower(), 0);
            }
            if (mirror && t < 8000) {
                assertTrue(route.waiting());
                assertSame(WheelSpeeds.STOP, w);
                continue; // Compare the entire post-delay trace with the original CRC.
            }
            assertFalse(route.waiting());
            assertNotEquals(AIM, route.phase);
            assertNotEquals(REAR_TURN, route.phase);
            if (w.frontLeft != 0) {
                if (route.phase == DEPART) {
                    departed = true;
                    assertEquals(!mirror, w.frontRight > 0);
                } else if (route.phase == CORNER) {
                    cornered = true;
                    assertTrue(w.frontRight < 0);
                } else {
                    assertTrue(w.frontLeft < 0 && w.frontRight < 0);
                }
            }
            trace.update(ByteBuffer.allocate(24).putInt(route.phase.ordinal()).putInt(stops)
                    .putInt((int)Math.round(w.frontLeft * 1e6)).putInt((int)Math.round(w.frontRight * 1e6))
                    .putInt((int)Math.round(w.rearLeft * 1e6)).putInt((int)Math.round(w.rearRight * 1e6)).array());
            if (route.phase == PARK) {
                if (parkStart < 0) {
                    parkStart = t;
                    // Baseline affca0e through the transition into PARK.
                    assertEquals(mirror ? 3868186997L : score ? 4218363547L : 3938780980L, trace.getValue());
                } else {
                    assertEquals(t - parkStart >= parkMs, w == WheelSpeeds.STOP);
                }
            }
            if (route.done()) {
                if (mirror) assertEquals(8000 + 8060, t);
                assertEquals(parkMs + 460, t - parkStart); // 450 ms brake sampled at 20 ms
                break;
            }
            ticks[0] += (int)Math.round(w.frontLeft * 30);
            ticks[1] += (int)Math.round(w.frontRight * 30);
            ticks[2] = ticks[0];
            yaw = Math.IEEEremainder(yaw + (w.frontRight-w.frontLeft)*.013, 2*Math.PI);
        }
        assertEquals(route.reason, COMPLETE, route.phase);
        assertTrue(departed && cornered);
        assertEquals(v.path.heading(PARK), route.heading, 3);
        // 9823aa1, 20 ms simulated samples, wheel powers rounded to 1 ppm.
        if (selection == null) assertEquals(1604605938L, trace.getValue());
        if (mirror) assertEquals(2268516712L, trace.getValue());
    }
}
