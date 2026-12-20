package org.firstinspires.ftc.teamcode.mechanisms.shooter;

import static org.junit.Assert.*;
import org.firstinspires.ftc.teamcode.mechanisms.shooter.ShooterSubsystemTest.Motor;
import org.junit.Test;

public class FlowerShaftTrialTest {
    private final Motor l = new Motor(), r = new Motor(), f = new Motor();
    private final FlowerShaftTrial trial = new FlowerShaftTrial(l.mock(),r.mock(),f.mock(),() -> 12);

    private void start(boolean full) {
        trial.read();
        trial.start(full);
        trial.written(0);
        assertEquals(full ? 1 : .9,l.power,0);
        assertEquals(l.power,r.power,0);
    }

    private void sample(int ms, int speed) {
        r.speed = speed;
        r.position += speed/50;
        trial.read();
        trial.sample(ms);
    }

    @Test public void measuredWindowIsNotPermissionToFeedEarly() {
        start(false);
        for (int ms=20; ms<3000; ms+=20) {
            sample(ms,3400);
            assertFalse(trial.canFeed(ms));
            assertEquals(0,f.power,0);
        }
        assertEquals(220,trial.readyMs);
        sample(3000,3400);
        assertTrue(trial.canFeed(3000));
        trial.beginFeed(3000);
        assertEquals(1,f.power,0);
        assertEquals(0,l.reads);
        trial.stop();
        assertEquals(0,l.power+r.power+f.power,0);
    }

    @Test public void fullPowerDoesNotImplyReadiness() {
        start(true);
        for (int ms=20; ms<=3200; ms+=20) sample(ms,3000);
        assertEquals(-1,trial.readyMs);
        assertFalse(trial.canFeed(3200));
        try { trial.beginFeed(3200); fail(); } catch (IllegalStateException expected) { trial.stop(); }
        assertEquals(0,f.power,0);
    }

    @Test public void lossOfShaftFeedback() {
        start(false);
        sample(20,3400);
        try { sample(40,0); fail(); } catch (IllegalStateException expected) { trial.stop(); }
        assertEquals(0,l.power+r.power,0);
    }

    @Test public void overcurrent() {
        start(true);
        l.overCurrent = true;
        try { trial.read(); fail(); } catch (IllegalStateException expected) { trial.stop(); }
        assertEquals(0,l.power+r.power,0);
    }
}
