package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.auto.FlowerCycle.*;
import static org.firstinspires.ftc.teamcode.auto.FlowerCycle.Phase.*;
import static org.junit.Assert.*;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import org.firstinspires.ftc.teamcode.drive.AutoDrive;
import org.firstinspires.ftc.teamcode.drive.DriveIO;
import org.firstinspires.ftc.teamcode.mechanisms.intake.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.mechanisms.shooter.ShooterSubsystemTest.Rig;
import org.firstinspires.ftc.teamcode.drive.WheelSpeeds;
import org.firstinspires.ftc.teamcode.vision.TargetObservation;
import org.junit.Test;

public class FlowerV1Test {
    private final int[] ticks = new int[3];
    private long now = 9000*MS;
    private final Acceptance checks = new Acceptance();

    private FlowerCycle simulated(long start) {
        checks.sweptClear = checks.fourPieceLimit = true;
        checks.downMs = checks.upMs = 400; // synthetic fixture only
        checks.returnIn = 2;
        return new FlowerCycle(checks, start, now, ticks, 0, HOME);
    }

    @Test public void registrationAndPhysicalGate() {
        assertEquals("ITOBOT: RED FLOWER V1", RedFlowerV1.class.getAnnotation(Autonomous.class).name());
        FlowerCycle c = new FlowerCycle(checks, 0, now, ticks, 0, HOME);
        assertEquals(ABORT, c.phase);
        assertSame(WheelSpeeds.STOP, c.wheels);
        checks.sweptClear = true;
        assertTrue(checks.block().contains("Four"));
        checks.fourPieceLimit = true;
        assertTrue(checks.block().contains("settling"));
        checks.upMs = checks.downMs = 400;
        assertTrue(checks.block().contains("tolerance"));
    }

    @Test public void goldenShotStopsBeforeGateAndSharedHardwareCanRestart() {
        Rig rig = Rig.configured();
        IntakeSubsystem intake = new IntakeSubsystem(p -> {},1,.25,.1);
        DriveIO drive = new DriveIO() {
            public void stop() {}
            public void setWheelSpeeds(WheelSpeeds speeds) { fail("Unexpected drive"); }
        };
        now = 0;
        RedDirectShoot.Run first = new RedDirectShoot.Run(drive,rig.shooter,intake,() -> now);
        for (int ms=0; ms<=9000; ms+=20) {
            now = ms*MS;
            rig.sample(ms,Double.NaN);
            first.step(now,ticks,0,true);
            assertSame(WheelSpeeds.STOP,first.route.wheels);
            if (ms < 9000) {
                rig.assertShooterPower(.90);
                rig.assertFeed(ms >= 3000);
                assertEquals(ms >= 3000 ? 1 : 0,intake.getCommandedPower(),0);
            }
        }
        assertEquals(TimedRoute.Phase.DRIVE_P1,first.route.phase);
        rig.assertStopped();
        assertEquals(0,intake.getCommandedPower(),0);
        FlowerCycle gated = new FlowerCycle(checks,0,now,ticks,0,Math.toRadians(first.route.heading));
        assertEquals(ABORT,gated.phase);
        assertSame(WheelSpeeds.STOP,gated.wheels);

        // Separate accepted-pose fixture. No movement or feeding during second spin-up.
        FlowerCycle c = aiming();
        while (c.phase == AIM) c.step(now+=20*MS,ticks,0,frame("RED AUDIENCE",0,now-MS));
        assertEquals(SPIN,c.phase);
        c.spinAt = now;
        rig.sample((int)(now/MS),Double.NaN);
        rig.shooter.startRedDirectShoot();
        while (c.phase == SPIN) {
            rig.assertFeed(false);
            rig.sample((int)((now+20*MS)/MS),Double.NaN);
            rig.shooter.update();
            c.step(now+=20*MS,ticks,0,TargetObservation.NONE);
            assertSame(WheelSpeeds.STOP,c.wheels);
        }
        assertEquals(FEED,c.phase);
        assertTrue(TimedAuto.applyScoring(TimedRoute.Phase.SPINUP,TimedRoute.Phase.FEED,rig.shooter,intake));
        rig.assertFeed(true);
        TimedAuto.stopAll(drive,rig.shooter,intake);
        rig.assertStopped();
    }

    @Test public void faultsStopWithoutCollection() {
        for (int i=0; i<4; i++) {
            FlowerCycle c = simulated(0);
            if (i == 0) c.step(now+MS, ticks, Double.NaN, TargetObservation.NONE);
            if (i == 1) c.step(now+101*MS, ticks, 0, TargetObservation.NONE);
            if (i == 2) c.step(now+MS, new int[]{0,0,60}, 0, TargetObservation.NONE);
            if (i == 3) for (int n=1; n<=60; n++) c.step(now+20*n*MS,ticks,0,TargetObservation.NONE);
            assertEquals(ABORT,c.phase);
            assertFalse(c.collecting);
            assertSame(WheelSpeeds.STOP,c.wheels);
        }
    }

    private TargetObservation frame(String id, double angle, long stamp) {
        double x = -Math.sin(angle), y = Math.cos(angle)-.12;
        return TargetObservation.camera(id,Math.hypot(x,y),Math.atan2(-x,y),0,stamp,80,x,y,0,0);
    }

    private FlowerCycle aiming() {
        FlowerCycle c = simulated(0);
        c.phase = AIM;
        return c;
    }

    @Test public void lossAndReacquisitionRequireFreshStationaryFrame() {
        FlowerCycle c = aiming();
        c.y += 1.6; // fixture with room for the full aiming sweep
        TargetObservation turn = frame("RED AUDIENCE",.12,now+MS);
        c.step(now+=20*MS,ticks,0,turn);
        assertTrue(c.wheels.frontLeft < 0);
        for (TargetObservation t : new TargetObservation[]{TargetObservation.NONE,turn,
                frame("RED SCORING",0,now+MS),frame("RED AUDIENCE",0,now-200*MS)}) {
            c.step(now+=20*MS,ticks,0,t);
            assertSame(WheelSpeeds.STOP,c.wheels);
            assertEquals(AIM,c.phase);
        }
        while (c.phase == AIM) c.step(now+=20*MS,ticks,0,frame("RED AUDIENCE",0,now-MS));
        assertEquals(SPIN,c.phase);
        c.spinAt = now;
        while (c.phase == SPIN) c.step(now+=20*MS,ticks,0,TargetObservation.NONE);
        assertEquals(3000,(now-c.spinAt)/MS);
        assertEquals(FEED,c.phase);
        assertEquals(6000,c.feedMs);
        ticks[0]++;
        c.step(now+=20*MS,ticks,0,TargetObservation.NONE);
        assertEquals(ABORT,c.phase);
    }

    @Test public void fallbackNeedsValidatedPoseAndHeading() {
        for (int i=0; i<4; i++) {
            now = 9000*MS;
            FlowerCycle c = aiming();
            checks.fallbackVerified = i != 0;
            checks.fallbackRad = .02;
            if (i == 1) c.heading += .04;
            if (i == 2) c.x += 3;
            while (c.phase == AIM) c.step(now+=20*MS,ticks,0,TargetObservation.NONE);
            assertEquals(i == 3,c.spinning);
        }
    }

    @Test public void noPivotIntoStartWallOrBlindShotAfterWrongCell() {
        FlowerCycle c = aiming();
        c.step(now+=20*MS,ticks,0,frame("RED AUDIENCE",.1,now-MS));
        assertEquals("No START pivot clearance",c.reason);
        assertSame(WheelSpeeds.STOP,c.wheels);
        c = aiming();
        checks.fallbackVerified = true;
        checks.fallbackRad = .02;
        c.step(now+=20*MS,ticks,0,frame("RED SCORING",0,now-MS));
        while (!c.done() && c.phase == AIM) c.step(now+=20*MS,ticks,0,TargetObservation.NONE);
        assertEquals(DONE,c.phase);
        assertFalse(c.spinning);
    }

    @Test public void partialFeedAndDeadline() {
        now = 24400*MS;
        FlowerCycle c = aiming();
        while (c.phase == AIM) c.step(now+=20*MS,ticks,0,frame("RED AUDIENCE",0,now-MS));
        c.spinAt = now;
        while (c.phase == SPIN) c.step(now+=20*MS,ticks,0,TargetObservation.NONE);
        assertEquals(FEED,c.phase);
        assertTrue(c.feedMs > 0 && c.feedMs < 1500);
        while (!c.done()) c.step(now+=20*MS,ticks,0,TargetObservation.NONE);
        assertEquals(DONE,c.phase);
        assertTrue(now < 29000*MS);
        assertFalse(c.spinning);
        now = 28800*MS;
        c = simulated(0);
        c.step(now+50*MS,ticks,0,TargetObservation.NONE);
        assertEquals(ABORT,c.phase);
    }

    @Test public void allLegsWithSeparateReturnClock() { simulate(true); }
    @Test public void realBudgetEndsBeforeSecondShot() { simulate(false); }

    // Synthetic tank response. A separate clock exercises late legs without relaxing production limits.
    private void simulate(boolean separateClock) {
        FlowerCycle c = simulated(separateClock ? now : 0);
        checks.concurrentSpin = true;
        List<Integer> lines = new ArrayList<>();
        double left = 0, right = 0, yaw = 0, velocity = 0;
        boolean deployed = false;
        int pivots = 0;
        while (!c.done() && c.phase != SPIN) {
            Phase before = c.phase;
            int leg = c.leg;
            long since = c.since;
            WheelSpeeds w = c.wheels;
            AutoDrive.check(w);
            assertTrue(Math.max(Math.abs(w.frontLeft), Math.abs(w.frontRight)) <= .600001);
            if (before == LINE && w.frontLeft != 0) {
                int sign = (leg == 0 ? -1 : 1)*(c.returning ? -1 : 1);
                assertTrue(sign*w.frontLeft > 0 && sign*w.frontRight > 0);
            }
            if (before == DOWN) deployed = true;
            if (before == UP) deployed = false;
            assertEquals(deployed && before != DOWN,c.collecting);
            double demand = (w.frontLeft+w.frontRight)*16;
            velocity += .22*(demand-velocity);
            left += velocity + (w.frontLeft-w.frontRight)*16;
            right += velocity + (w.frontRight-w.frontLeft)*16;
            ticks[0] = ticks[2] = (int)Math.round(left);
            ticks[1] = (int)Math.round(right);
            yaw += (w.frontRight-w.frontLeft)*.03;
            c.step(now+=20*MS,ticks,yaw,frame("RED AUDIENCE",0,now-MS));
            if (c.phase != before || leg != c.leg || since != c.since) {
                System.out.println("TRACE "+before+" "+leg+" "+(now-since)/MS+" "+c.x+" "+c.y+" "+c.reason);
                if (before == LINE) lines.add(leg);
                if (before == PIVOT) pivots++;
                if (separateClock && before == LINE && leg == 3 && c.leg == 3 && !c.done()) {
                    assertTrue(c.returning && c.collecting);
                    FlowerCycle back = new FlowerCycle(checks,now,now,ticks,yaw,c.heading);
                    back.x = c.x;
                    back.y = c.y;
                    back.collecting = true;
                    back.returnFromFlower(now);
                    c = back;
                }
                if (c.phase == DOWN) assertEquals(PIVOT,before);
                if (c.phase == UP) assertTrue(c.spinning);
            }
        }
        if (separateClock) {
            assertEquals(ABORT,c.phase);
            assertEquals("START wall envelope",c.reason);
            assertTrue(c.y < Y[0]);
            assertFalse(c.spinning);
            assertEquals(Arrays.asList(0,1,2,3,3,2,1,0),lines);
            assertEquals(6,pivots);
        } else {
            assertEquals("Insufficient collection/exit budget",c.reason);
            assertFalse(c.spinning || c.collecting);
            assertSame(WheelSpeeds.STOP,c.wheels);
        }
    }
}
