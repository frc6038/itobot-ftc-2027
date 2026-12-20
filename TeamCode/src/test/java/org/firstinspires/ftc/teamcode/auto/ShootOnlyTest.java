package org.firstinspires.ftc.teamcode.auto;

import static org.junit.Assert.*;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.hardware.DcMotor;
import java.lang.reflect.Proxy;
import java.util.ArrayList;
import java.util.List;
import org.firstinspires.ftc.teamcode.mechanisms.intake.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.mechanisms.shooter.ShooterSubsystemTest.Rig;
import org.junit.Test;

public class ShootOnlyTest {
    private final Rig rig = Rig.configured();
    private long ms;
    private boolean ready = true, failWrite;
    private double intakePower;
    private final IntakeSubsystem intake = new IntakeSubsystem(power -> {
        if (power > 0 && failWrite) throw new IllegalStateException("intake");
        intakePower = power;
        if (power > 0) ms += 23; // Feed timing starts after this write.
    }, 1, .25, .1);
    private ShootOnly.Run run = new ShootOnly.Run(rig.shooter, intake, () -> ready, () -> ms * 1000000);

    private void at(int time) {
        ms = time;
        rig.sample(time, Double.NaN);
        run.step();
    }

    private void active(boolean feeding) {
        rig.assertShooterPower(.90);
        rig.assertFeed(feeding);
        assertEquals(feeding ? 1 : 0, intakePower, 0);
    }

    private void terminal() {
        rig.assertStopped();
        assertEquals(0, intakePower, 0);
        ready = true;
        failWrite = false;
        run.start();
        at((int)ms + 20);
        rig.assertStopped();
        assertEquals(0, intakePower, 0);
    }

    @Test public void registrationAndInitOnlyZeroWrites() {
        Autonomous entry = ShootOnly.class.getAnnotation(Autonomous.class);
        assertEquals("ITOBOT: SHOOT ONLY", entry.name());
        assertEquals("Competition", entry.group());
        List<DcMotor> motors = new ArrayList<>();
        int[] writes = new int[8];
        for (int i = 0; i < writes.length; i++) {
            int index = i;
            motors.add((DcMotor)Proxy.newProxyInstance(getClass().getClassLoader(),
                    new Class<?>[]{DcMotor.class}, (motor, method, args) -> {
                        assertEquals("setPower", method.getName());
                        assertEquals(0, (double)args[0], 0);
                        writes[index]++;
                        return null;
                    }));
        }
        ShootOnly.zeroMotors(motors);
        run.step();
        rig.assertStopped();
        assertEquals(0, intakePower, 0);
        run.start();
        at(3000);
        at(9023);
        for (int count : writes) assertEquals(1, count);
    }

    @Test public void fullPowerTimedFromSuccessfulCommandsThenLatchedOff() {
        run.start();
        active(false);
        for (int t = 20; t < 3000; t += 20) { at(t); active(false); }
        at(2999);
        active(false);
        at(3000);
        active(true);
        for (int t = 3043; t < 9023; t += 20) { at(t); active(true); }
        at(9022);
        active(true);
        at(9023);
        assertEquals("Complete", run.status);
        terminal();
        at(30000);
        terminal();
    }

    @Test public void spinupStartsAfterHardwareReturns() {
        ShootOnly.Run delayed = new ShootOnly.Run(rig.shooter, intake, () -> true, () -> {
            if (ms == 0 && rig.shooter.bothCommanded()) ms = 37;
            return ms * 1000000;
        });
        delayed.start();
        rig.sample(3036, Double.NaN);
        ms = 3036;
        delayed.step();
        active(false);
        ms++;
        delayed.step();
        active(true);
        delayed.stop("FTC STOP");
        rig.assertStopped();
    }

    @Test public void stopBeforeStart() { run.stop("FTC STOP"); terminal(); }

    @Test public void stopDuringSpinup() {
        run.start();
        active(false);
        run.stop("FTC STOP");
        terminal();
    }

    @Test public void stopDuringFeed() {
        run.start();
        at(3000);
        active(true);
        run.stop("FTC STOP");
        terminal();
    }

    @Test public void hubOvercurrentDuringFeed() {
        run.start();
        at(3000);
        active(true);
        rig.simulateShooterOvercurrent();
        run.step();
        assertTrue(run.status.contains("overcurrent"));
        terminal();
    }

    @Test public void intakeChannelFaultDuringSpinup() {
        run.start();
        ready = false;
        run.step();
        terminal();
    }

    @Test public void failedIntakeWriteAlsoStopsFeederAndShooter() {
        run.start();
        failWrite = true;
        at(3000);
        assertTrue(run.status.contains("Hardware I/O"));
        terminal();
    }

    @Test public void deadlineDuringFeedWriteCutsAllOutputs() {
        run.start();
        at(28990);
        assertEquals("Deadline", run.status);
        terminal();
    }

    @Test public void deadlinePreventsLateFeed() {
        run.start();
        at(29000);
        assertEquals("Deadline", run.status);
        terminal();
    }

    private void startDelayed() {
        run = new ShootOnly.Run(rig.shooter, intake, () -> ready, () -> ms * 1_000_000L,
                ShootOnly10S.DELAY_MS);
        run.start();
    }

    private void idle() {
        rig.assertStopped();
        assertEquals(0, intakePower, 0);
    }

    @Test public void delayedEntryCountsFromStartThenUsesSameScoringTimes() {
        Autonomous entry = ShootOnly10S.class.getAnnotation(Autonomous.class);
        assertEquals("ITOBOT: SHOOT ONLY 10S", entry.name());
        assertEquals("Competition", entry.group());
        ms = 500;
        startDelayed();
        assertEquals("Wait 10000 ms", run.status);
        idle();
        for (int t = 520; t < 10500; t += 20) { at(t); idle(); }
        at(10499);
        assertEquals("Wait 1 ms", run.status);
        idle();
        at(10500);
        active(false);
        at(13499);
        active(false);
        at(13500);
        active(true);
        at(19522);
        active(true);
        at(19523);
        assertEquals("Complete", run.status);
        terminal();
    }

    @Test public void stopDuringCountdownPreventsLateStart() {
        startDelayed();
        at(9999);
        run.stop("FTC STOP");
        terminal();
        at(15000);
        idle();
    }

    @Test public void faultAtCountdownEndPreventsShot() {
        startDelayed();
        ready = false;
        at(10000);
        assertEquals("Intake channel fault", run.status);
        terminal();
    }

    @Test public void delayDoesNotExtendDeadlineDuringFeedWrite() {
        startDelayed();
        at(10000);
        active(false);
        at(28990);
        assertEquals("Deadline", run.status);
        terminal();
    }

    @Test public void firstLoopAtDeadlineCannotStartShooter() {
        startDelayed();
        at(29000);
        assertEquals("Deadline", run.status);
        terminal();
    }
}
