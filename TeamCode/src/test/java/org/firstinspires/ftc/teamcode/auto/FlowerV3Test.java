package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.auto.FlowerCycle.*;
import static org.firstinspires.ftc.teamcode.auto.FlowerV3Diagnostic.Trial.*;
import static org.junit.Assert.*;
import org.firstinspires.ftc.teamcode.drive.AutoDrive;
import org.firstinspires.ftc.teamcode.drive.WheelSpeeds;
import org.junit.Test;

public class FlowerV3Test {
    @Test public void continuousRestRequiresEncodersAndImu() {
        FlowerRest rest = new FlowerRest();
        int[] ticks = new int[3];
        for (int n=1; n<=14; n++) rest.sample(n*20*MS,ticks,0,0,false);
        assertTrue(rest.quiet);
        ticks[2]++;
        rest.sample(300*MS,ticks,0,0,false);
        assertFalse(rest.quiet);
        for (int n=16; n<=30; n++) rest.sample(n*20*MS,ticks,0,.06,false);
        assertFalse(rest.quiet);
        for (int n=31; n<=45; n++) rest.sample(n*20*MS,ticks,0,0,false);
        assertTrue(rest.quiet);
        rest.sample(920*MS,ticks,0,0,true);
        assertFalse(rest.quiet);
        try { rest.sample(1040*MS,ticks,0,0,false); fail(); }
        catch (IllegalStateException expected) { assertFalse(rest.quiet); }
    }

    @Test public void slowDriftCannotAccumulateQuietTime() {
        FlowerRest rest = new FlowerRest();
        for (int n=1; n<=50; n++) {
            rest.sample(n*20*MS,new int[3],n*.0007,.035,false);
            assertFalse(rest.quiet);
        }
    }

    // Independent segment cost experiment with V2's synthetic response. A prior
    // stationary window must be measured again if motion or drift interrupts it.
    private int cost(double demand, boolean pivot, double cap, boolean reuse) {
        MotionPrimitive m = pivot ? new MotionPrimitive.Turn(Math.toRadians(Math.abs(demand)))
                : new MotionPrimitive.Straight(Math.abs(demand)/IN_PER_TICK,cap);
        m.allowScrub = pivot;
        FlowerRest rest = new FlowerRest();
        int[] ticks = new int[3];
        double l=0, r=0, yaw=0, rate=0, v=0;
        for (long t=20; t<=300; t+=20) rest.sample(t*MS,ticks,yaw,rate,false);
        WheelSpeeds w = WheelSpeeds.STOP;
        for (int ms=20; ms<(pivot ? 5000 : 4500); ms+=20) {
            long now = (ms+300)*MS;
            rest.sample(now,ticks,yaw,rate,MotionPrimitive.PivotRest.powered(w));
            int sign = (int)Math.signum(demand);
            w = m.step(now,ticks,yaw,m.sign != 0 || m.ready ? sign : 0);
            if (reuse && ms == 20 && rest.quiet) m.begin(now,sign);
            if (pivot && Math.abs(w.frontLeft) > cap)
                w = AutoDrive.mix(0,Math.copySign(cap,w.frontLeft));
            AutoDrive.check(w);
            if (m.done) {
                assertTrue(m.state,m.settled);
                if (!reuse || rest.quiet) return ms;
            }
            v += .22*((w.frontLeft+w.frontRight)*16-v);
            l += v+(w.frontLeft-w.frontRight)*16;
            r += v+(w.frontRight-w.frontLeft)*16;
            ticks[0] = ticks[2] = (int)Math.round(l);
            ticks[1] = (int)Math.round(r);
            rate = (w.frontRight-w.frontLeft)*1.5;
            yaw += rate*.02;
        }
        throw new AssertionError("Motion timeout");
    }

    private int route(boolean reuse, double shortCap) {
        double diag = Math.hypot(X[3]-X[1],Y[3]-Y[1]);
        int lines = cost(-distance(0),false,.60,false)
                +cost(diag,false,.60,reuse)+cost(-diag,false,.60,reuse)
                +cost(distance(3),false,.35,reuse)+cost(-distance(3),false,.35,reuse);
        int small = cost(LEFT_34.degrees(),true,shortCap,reuse)
                +cost(RIGHT_34.degrees(),true,shortCap,reuse);
        int large = cost(LEFT_123.degrees(),true,LEFT_123.cap(),reuse)
                +cost(RIGHT_123.degrees(),true,RIGHT_123.cap(),reuse);
        System.out.println("C reuse="+reuse+" shortCap="+shortCap+" lines="+lines
                +" small="+small+" large="+large);
        return lines+small+large;
    }

    @Test public void candidateCSensitivity() {
        assertEquals(21360,route(false,.60));
        int ordinary = route(true,.60);
        int bounded = route(true,LEFT_34.cap());
        assertTrue(ordinary < 21360);
        for (int feed : new int[]{6000,4000,3000}) {
            // Upper bound on overlap: intake primed during DOWN, shooter fully ready on return.
            int aligned = 3000+feed+bounded+400+400+20;
            int available = Math.max(0,Math.min(6000,28750-aligned));
            System.out.println("C feed="+feed+" aligned="+aligned+" available="+available);
            assertTrue(aligned > 25750);
        }
        assertFalse(new Acceptance().block().isEmpty());
        assertFalse(new Acceptance().concurrentSpin);
    }
}
