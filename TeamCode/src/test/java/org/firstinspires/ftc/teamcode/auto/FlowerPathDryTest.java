package org.firstinspires.ftc.teamcode.auto;

import static org.junit.Assert.*;
import static org.firstinspires.ftc.teamcode.auto.FlowerCycle.MS;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.drive.AutoDrive;
import org.firstinspires.ftc.teamcode.drive.WheelSpeeds;
import org.junit.Test;

public class FlowerPathDryTest {
    @Test public void dryC() {
        assertEquals("ITOBOT: FLOWER PATH TEST",FlowerPathTest.class.getAnnotation(Autonomous.class).name());
        FlowerPath p = new FlowerPath(0);
        int[] ticks = new int[3];
        double l=0,r=0,yaw=0,v=0;
        int events=0;
        for (long ms=20; ms<=29000 && !p.done(); ms+=20) {
            WheelSpeeds w = p.wheels;
            AutoDrive.check(w);
            if (!p.pivot() && w.frontLeft != 0)
                assertEquals(p.index==0 || p.index==5 || p.index==7,w.frontLeft<0);
            v += .22*((w.frontLeft+w.frontRight)*16-v);
            l += v+(w.frontLeft-w.frontRight)*16;
            r += v+(w.frontRight-w.frontLeft)*16;
            ticks[0]=ticks[2]=(int)Math.round(l);
            ticks[1]=(int)Math.round(r);
            double rate=(w.frontRight-w.frontLeft)*1.5;
            yaw += rate*.02;
            p.step(ms*MS,ticks,yaw,rate,false);
            if (!p.event.isEmpty()) {
                System.out.println(ms+" "+p.event);
                assertTrue(p.event.startsWith(FlowerPath.NAMES[events++]));
                assertFalse(MotionPrimitive.PivotRest.powered(p.wheels));
            }
        }
        assertEquals(p.phase()+p.status(),"Complete",p.reason);
        assertEquals(9,events);
    }

    @Test public void immediateStop() {
        for (int i=0;i<4;i++) {
            FlowerPath p = new FlowerPath(0);
            int[] ticks = new int[3];
            for (int t=20;t<=440;t+=20) p.step(t*MS,ticks,0,0,false);
            assertTrue(p.wheels.frontLeft<0);
            p.step(i==1?28850*MS:460*MS,ticks,i==2?Double.NaN:0,0,i==0);
            if (i==3) for (int t=480;t<=1200;t+=20) p.step(t*MS,ticks,0,0,false);
            assertTrue(p.done());
            assertSame(WheelSpeeds.STOP,p.wheels);
            if (i==0) assertEquals("B abort",p.reason);
            if (i==1) assertEquals("Deadline",p.reason);
        }
    }
}
