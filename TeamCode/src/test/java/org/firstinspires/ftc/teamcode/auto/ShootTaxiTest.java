package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.auto.ShootTaxi.Phase.*;
import static org.junit.Assert.*;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.drive.AutoDrive;
import org.firstinspires.ftc.teamcode.drive.WheelSpeeds;
import org.firstinspires.ftc.teamcode.mechanisms.intake.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.mechanisms.shooter.ShooterSubsystemTest.Rig;
import org.junit.Test;

public class ShootTaxiTest {
    private static final long START = 7000000000L;
    private long now = START;
    private final Rig rig = Rig.configured();
    private final IntakeSubsystem intake = new IntakeSubsystem(p -> {}, 1, .25, .1);
    private final ShootTaxi.Run run = new ShootTaxi.Run(
            new ShootOnly.Run(rig.shooter, intake, () -> true, () -> now));
    private int[] ticks = {900, -300, 400};
    private double yaw = 3.13;
    private boolean ready = true;

    private WheelSpeeds at(int ms) {
        now = START + ms * 1000000L;
        rig.sample(ms, Double.NaN);
        WheelSpeeds w = run.step(now, ticks, yaw, ready);
        AutoDrive.check(w);
        if (ms < 26000 || run.done()) assertSame(WheelSpeeds.STOP, w);
        if (run.phase != SPINUP && run.phase != FEED) {
            rig.assertStopped();
            assertEquals(0, intake.getCommandedPower(), 0);
        }
        assertTrue(w.frontLeft <= 0 && w.frontLeft >= -.40);
        assertTrue(w.frontRight <= 0 && w.frontRight >= -.40);
        return w;
    }

    private void arm() {
        run.start(START);
        for (int t = 0; t < 26000; t += 20) {
            if (t == 24000) ticks = new int[]{4200, -600, 300}; // Not part of taxi travel
            at(t);
            if (t < 9000) {
                assertEquals(t < 3000 ? SPINUP : FEED, run.phase);
                rig.assertShooterPower(.90);
                rig.assertFeed(t >= 3000);
                assertEquals(t < 3000 ? 0 : 1, intake.getCommandedPower(), 0);
            } else assertEquals(WAIT, run.phase);
        }
    }

    private void move(int delta) {
        for (int i = 0; i < 3; i++) ticks[i] += delta;
    }

    @Test public void shootWaitReverseBrakeSettleOnce() {
        Autonomous entry = ShootTaxi.class.getAnnotation(Autonomous.class);
        assertEquals("ITOBOT: SHOOT TAXI", entry.name());
        assertEquals("Competition", entry.group());
        assertEquals(395, ShootTaxi.Run.TARGET, .1);
        arm();
        double x = 0, velocity = 0, peak = 0;
        boolean braking = false;
        for (int t = 26000; t <= 28500 && !run.done(); t += 20) {
            WheelSpeeds w = at(t);
            assertEquals(w.frontLeft, w.frontRight, 0);
            double power = -w.frontLeft;
            if (t == 26000) assertEquals(0, power, 0);
            if (t == 26020) assertTrue(power > 0 && power <= .045);
            peak = Math.max(peak, power);
            if (!braking && run.motion.braking) {
                assertTrue(-x < ShootTaxi.Run.TARGET);
                braking = true;
            }
            if (braking) assertEquals(0, power, 0);
            // Synthetic response using the same coast model as StraightTickRunTest.
            velocity += Math.max(-.02 * 2237, Math.min(.02 * 2237, power * 1675 - velocity));
            double next = x - .02 * velocity;
            move((int)Math.round(next) - (int)Math.round(x));
            x = next;
        }
        assertTrue(braking);
        assertEquals(.40, peak, 1e-9);
        assertEquals(run.reason, COMPLETE, run.phase);
        assertEquals(-395, run.motion.position, 40);
        run.start(now);
        at(30000);
        assertEquals(COMPLETE, run.phase);
    }

    @Test public void wrappedHeadingCorrectionAndThreeEncoderWeighting() {
        arm();
        at(26000);
        yaw = -3.13;
        ticks[0] -= 2;
        ticks[1] -= 6;
        ticks[2] -= 4;
        WheelSpeeds w = at(26020);
        assertEquals(-4.5, run.motion.position, 0);
        assertTrue(w.frontRight < w.frontLeft && w.frontLeft < 0);
    }

    private void latchedAbort() {
        assertEquals(ABORT, run.phase);
        ready = true;
        run.start(now);
        at(30000);
        assertEquals(ABORT, run.phase);
    }

    @Test public void stopDuringEveryActivePhase() {
        for (ShootTaxi.Phase phase : new ShootTaxi.Phase[]{SPINUP, FEED, WAIT, TAXI}) {
            ShootTaxiTest test = new ShootTaxiTest();
            test.run.start(START);
            for (int t = 0; t <= 26020; t += 20) {
                test.at(t);
                if (test.run.phase == phase && (phase != TAXI || t == 26020)) break;
            }
            assertEquals(phase, test.run.phase);
            test.run.abort("FTC STOP");
            test.latchedAbort();
        }
    }

    @Test public void overcurrentDuringFeedCancelsDeparture() {
        run.start(START);
        at(0);
        at(3000);
        rig.simulateShooterOvercurrent();
        at(3020);
        latchedAbort();
    }

    @Test public void channelFaultDuringWaitCannotRecover() {
        arm();
        ready = false;
        at(25990);
        ready = true;
        at(26000);
        latchedAbort();
    }

    @Test public void failedImuStopsPoweredTaxi() {
        arm();
        at(26000);
        assertTrue(at(26020).frontLeft < 0);
        yaw = Double.NaN;
        at(26040);
        latchedAbort();
    }

    @Test public void stalledEncoderStopsTaxi() {
        arm();
        for (int t = 26000; t <= 26600; t += 20) at(t);
        assertTrue(run.reason.contains("Stall"));
        latchedAbort();
    }

    @Test public void delayedScoringCannotFeedInTaxiWindow() {
        run.start(START);
        at(0);
        at(26000);
        assertEquals("Scoring overrun", run.reason);
        latchedAbort();
    }

    @Test public void departureRequiresStationaryEncoders() {
        arm();
        move(1);
        at(26000);
        latchedAbort();
    }

    @Test public void insufficientTimeSkipsTaxi() {
        arm();
        at(26260);
        assertEquals("Late or unsettled start", run.reason);
        latchedAbort();
    }

    @Test public void slowProgressCannotConsumeBrakeReserve() {
        arm();
        for (int t = 26000; t < 28000; t += 20) {
            assertEquals(t > 26000, at(t).frontLeft < 0);
            move(-1);
        }
        at(28000);
        assertEquals("Taxi timeout", run.reason);
        at(28500);
        latchedAbort();
    }

    @Test public void delayedLoopAtHardStopOrGlobalDeadline() {
        for (int cutoff : new int[]{28500, 29000}) {
            ShootTaxiTest test = new ShootTaxiTest();
            test.arm();
            test.at(26000);
            assertTrue(test.at(26020).frontLeft < 0);
            test.at(cutoff);
            assertEquals(cutoff == 28500 ? "Taxi timeout" : "Deadline", test.run.reason);
            test.latchedAbort();
        }
    }
}
