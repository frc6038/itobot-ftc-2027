package org.firstinspires.ftc.teamcode.auto;

import static org.junit.Assert.*;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import java.lang.reflect.Proxy;
import java.util.Arrays;
import org.firstinspires.ftc.teamcode.drive.RevMecanumDriveIO;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.teamcode.config.RobotConfig.Drive;
import org.firstinspires.ftc.teamcode.drive.WheelSpeeds;
import org.junit.Test;

public class MirrorCommandTest {
    private long now;
    private final double[] power = new double[8];

    private DcMotorEx motor(int i) {
        return (DcMotorEx) Proxy.newProxyInstance(getClass().getClassLoader(),new Class[]{DcMotorEx.class},
                (proxy,method,args) -> {
                    if (method.getName().equals("setMode") || method.getName().equals("setDirection")
                            || method.getName().equals("setZeroPowerBehavior")) return null;
                    if (!method.getName().equals("setPower")) throw new AssertionError(method);
                    power[i] = (double)args[0];
                    return null;
                });
    }

    @Test public void allRegisteredCompetitionMirrors() throws Exception {
        int count = 0;
        for (Class<?> entry : RedDirectShoot.class.getClasses()) {
            Autonomous a = entry.getAnnotation(Autonomous.class);
            if (a == null || !a.name().endsWith("MIRROR")) continue;
            assertEquals("Competition",a.group());
            RedDirectShoot op = (RedDirectShoot)entry.getConstructor().newInstance();
            simulate(op,a.name());
            count++;
        }
        assertEquals(4,count);
    }

    private void simulate(RedDirectShoot op,String label) {
        long start = now = 123456789L;
        RevMecanumDriveIO io = new RevMecanumDriveIO(new HardwareMap(null,null) {
            @Override public <T> T get(Class<? extends T> type, String name) {
                int i = Arrays.asList(Drive.FRONT_LEFT_NAME,Drive.FRONT_RIGHT_NAME,
                        Drive.REAR_LEFT_NAME,Drive.REAR_RIGHT_NAME).indexOf(name);
                assertTrue(i >= 0);
                return type.cast(motor(i));
            }
        });
        RedDirectShoot.Run run = op.createRun(io,()->now);
        VariantRoute r = run.route;
        assertEquals(label,r.variant.label);
        DcMotorEx[] aux = {motor(4),motor(5),motor(6),motor(7)};

        Arrays.fill(power,.7);
        int[] ticks = new int[3];
        double yaw = 2.8;
        int stage = -1;
        for (int t=0; t<=29000; t+=20) {
            now = start+t*1000000L;
            run.step(now,ticks,yaw,false);
            assertNotEquals(r.reason,TimedRoute.Phase.ABORT,r.phase);
            if (r.done()) {
                run.stop("Complete");
                assertArrayEquals(new double[8],power,0);
                assertEquals(21120,t);
                break;
            }
            boolean first = run.writeMirror(io::setAutonomousWheelSpeeds,aux);
            assertEquals(power[0],power[2],0);
            assertEquals(power[1],power[3],0);
            assertEquals(t == 8020,first);
            assertEquals(t < 8000,r.waiting());
            for (int i=t<=8000 ? 0 : 4; i<8; i++) assertEquals(0,power[i],0);
            if (t<8000) continue;
            if (stage != r.stage) {
                assertEquals(++stage,r.stage);
                assertEquals(new int[]{8000,9260,11740,13280,14500,16380,19280}[stage],t);
            }
            if (power[0] != 0) {
                if (stage%2 == 0) assertTrue(power[0]<0 && power[1]<0);
                else assertEquals(stage == 5,power[1]>0);
            }
            ticks[0] += (int)Math.round(power[0]*30);
            ticks[1] += (int)Math.round(power[1]*30);
            ticks[2] = ticks[0];
            yaw = Math.IEEEremainder(yaw+(power[1]-power[0])*.013,2*Math.PI);
        }
        assertEquals(start+8000000000L,r.delayCompleted);
        assertEquals(start+8020000000L,run.firstCommand);
        assertEquals(6,stage);
        assertEquals(TimedRoute.Phase.COMPLETE,r.phase);
        assertEquals(r.path.plan.heading[3],r.heading,3);
    }
}
