package org.firstinspires.ftc.teamcode.auto;

import static org.junit.Assert.*;
import org.junit.Test;
import org.firstinspires.ftc.teamcode.drive.AutoDrive;
import org.firstinspires.ftc.teamcode.drive.WheelSpeeds;

public class SideParkTest {
    @Test public void bothSidesWaitThenReverseContinuously() {
        for (SidePark op : new SidePark[]{new SidePark.Red(),new SidePark.Blue()}) {
            SidePark.Run r = new SidePark.Run(op.field,0);
            int[] ticks = new int[3];
            double l=0,right=0,yaw=2.4,v=0;
            boolean moving=false;
            for (int t=0;t<=29000;t+=20) {
                WheelSpeeds w = r.step(t*SidePark.MS,ticks,yaw);
                AutoDrive.check(w);
                if (!r.reason.isEmpty()) {
                    System.out.println("Side complete "+t+" "+r.distance+" "+r.reason);
                    assertSame(WheelSpeeds.STOP,w);
                    break;
                }
                if (t<=15000) assertSame(WheelSpeeds.STOP,w);
                if (t==15020) assertTrue(w.frontLeft<0);
                if (w.frontLeft!=0) {
                    assertTrue(w.frontLeft<0 && w.frontRight<0);
                    assertTrue(Math.min(w.frontLeft,w.frontRight)>=-.60);
                    moving=true;
                } else if (moving) assertTrue(r.distance>r.first);
                double angle = r.heading;
                assertTrue(r.wall-8*Math.abs(Math.sin(angle))-7.7911*Math.abs(Math.cos(angle))>1.5);
                v += .22*((w.frontLeft+w.frontRight)*16-v);
                l += v+(w.frontLeft-w.frontRight)*16;
                right += v+(w.frontRight-w.frontLeft)*16;
                ticks[0]=ticks[2]=(int)Math.round(l);
                ticks[1]=(int)Math.round(right);
                yaw += (w.frontRight-w.frontLeft)*.03;
            }
            assertEquals("P2 settled",r.reason);
            assertEquals(42.467061,r.total,.000001);
            assertEquals(r.total,r.distance,1.08);
        }
    }

    @Test public void sensorAndDeadlineChecksDuringHold() {
        for (int i=0;i<3;i++) {
            SidePark.Run r = new SidePark.Run(FieldRoute.IDENTITY,0);
            r.step(0,new int[3],0);
            assertSame(WheelSpeeds.STOP,r.step((i==0 ? 29000 : 20)*SidePark.MS,
                    new int[]{0,0,i==1 ? 300 : 0},i==2 ? Double.NaN : 0));
            assertFalse(r.reason.isEmpty());
            if (i==0) assertEquals("Deadline",r.reason);
        }
    }
}
