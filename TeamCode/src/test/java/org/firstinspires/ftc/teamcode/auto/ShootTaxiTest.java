package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.auto.ShootTaxi.Phase.*;
import static org.junit.Assert.*;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.drive.AutoDrive;
import org.firstinspires.ftc.teamcode.drive.RevMecanumDriveIO;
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
    private boolean drift;
    private double yaw = 3.13;
    private boolean ready = true;

    private WheelSpeeds at(int ms) {
        now = START + ms * 1000000L;
        rig.sample(ms, Double.NaN);
        WheelSpeeds w = run.step(now, ticks, yaw, ready);
        RevMecanumDriveIO.checkShootTaxiLeft(w);
        if (ms < 26000 || run.done()) assertSame(WheelSpeeds.STOP, w);
        if (run.phase != SPINUP && run.phase != FEED) {
            rig.assertStopped();
            assertEquals(0, intake.getCommandedPower(), 0);
        }
        assertTrue(w.frontLeft <= 0 && w.frontLeft >= -.40);
        assertTrue(w.frontRight >= 0 && w.frontRight <= .40);
        return w;
    }

    private void arm() {
        run.start(START);
        for (int t = 0; t < 26000; t += 20) {
            if (t == 24000 && drift) yaw = -3.13;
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

    private void left() {
        ticks[0] -= 4;
        ticks[1] += 4;
        ticks[2] += 4;
    }

    @Test public void timedLeftOnceWithNoLongitudinalTarget() {
        Autonomous entry = ShootTaxi.class.getAnnotation(Autonomous.class);
        assertEquals("ITOBOT: SHOOT TAXI", entry.name());
        assertEquals("Competition", entry.group());
        arm();
        at(26000);
        for (int t = 26020; t < 27200; t += 20) {
            left();
            WheelSpeeds w = at(t);
            double p = Math.min(.30, .0022 * (t - 26000));
            assertEquals(-p, w.frontLeft, 1e-9);
            assertEquals(p, w.frontRight, 1e-9);
            assertEquals(p, w.rearLeft, 1e-9);
            assertEquals(-p, w.rearRight, 1e-9);
            assertThrows(IllegalArgumentException.class, () -> AutoDrive.check(w));
        }
        left();
        at(27200);
        assertEquals(COMPLETE, run.phase);
        String log = run.log(now, WheelSpeeds.STOP);
        assertTrue(log.contains("moveMs=1200"));
        assertTrue(log.contains("[-240, 240, 240]"));
        assertTrue(log.contains("reason=Timed strafe complete"));
        run.start(now);
        at(30000);
        assertEquals(COMPLETE, run.phase);
    }

    @Test public void wrappedHeadingCorrectionUsesStartYawAndCapsPower() {
        drift = true;
        arm();
        yaw = -3.13;
        at(26000);
        for (int t = 26020; t <= 26200; t += 20) {
            yaw += .014;
            left();
            WheelSpeeds w = at(t);
            assertTrue(w.rearLeft > w.frontRight);
            assertTrue(w.frontLeft > w.rearRight);
            if (t == 26200) assertEquals(.40, w.rearLeft, 1e-9);
        }
    }

    @Test public void restrictedPathRejectsWrongOrUnsafeMixes() {
        for (WheelSpeeds w : new WheelSpeeds[]{AutoDrive.mix(-.3, 0), AutoDrive.mix(0,.1),
                new WheelSpeeds(.3,-.3,-.3,.3), new WheelSpeeds(-.41,.41,.41,-.41),
                new WheelSpeeds(Double.NaN,0,0,0), new WheelSpeeds(-.3,.3,.3,.3)})
            assertThrows(IllegalArgumentException.class, () -> RevMecanumDriveIO.checkShootTaxiLeft(w));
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
        at(26820);
        assertEquals("Late or unsettled start", run.reason);
        latchedAbort();
    }

    @Test public void overcurrentSignalDuringStrafeLatchesOff() {
        arm();
        at(26000);
        assertTrue(at(26020).frontLeft < 0);
        ready = false;
        at(26040);
        latchedAbort();
    }

    @Test public void oneBlockedWheelAfterBreakawayStopsStrafe() {
        arm();
        at(26000);
        for (int t = 26020; t <= 26560; t += 20) {
            left();
            if (t > 26360) ticks[2] -= 4;
            at(t);
        }
        assertEquals("Stall 2", run.reason);
        latchedAbort();
    }

    @Test public void delayedLoopAtHardStopOrGlobalDeadline() {
        for (int cutoff : new int[]{28000, 28500, 29000}) {
            ShootTaxiTest test = new ShootTaxiTest();
            test.arm();
            test.at(26000);
            assertTrue(test.at(26020).frontLeft < 0);
            test.at(cutoff);
            assertEquals(cutoff < 29000 ? "Taxi timeout" : "Deadline", test.run.reason);
            test.latchedAbort();
        }
    }
}
