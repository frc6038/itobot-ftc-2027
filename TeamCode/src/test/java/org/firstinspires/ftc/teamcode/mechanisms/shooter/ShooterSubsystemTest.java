package org.firstinspires.ftc.teamcode.mechanisms.shooter;

import static org.junit.Assert.*;

import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.junit.Test;

import java.lang.reflect.Proxy;

public class ShooterSubsystemTest {
    static class Motor {
        double velocity, power;
        boolean failStop;

        DcMotorEx mock() {
            return (DcMotorEx)
                    Proxy.newProxyInstance(
                            getClass().getClassLoader(),
                            new Class<?>[] {DcMotorEx.class},
                            (proxy, method, args) -> {
                                switch (method.getName()) {
                                    case "getCurrentPosition":
                                        return 0;
                                    case "setVelocity":
                                        velocity = (double) args[0];
                                        return null;
                                    case "setPower":
                                        power = (double) args[0];
                                        if (failStop) throw new IllegalStateException();
                                        velocity = 0;
                                        return null;
                                    default:
                                        throw new AssertionError(method);
                                }
                            });
        }
    }

    @Test
    public void hubTargetsAndExceptionalStop() {
        Motor left = new Motor(), right = new Motor(), feed = new Motor();
        SpeedGate gate = new SpeedGate(1000, 1234);
        ShooterSubsystem s = new ShooterSubsystem(left.mock(), right.mock(), feed.mock(), gate);
        s.trial();
        assertEquals(1000, left.velocity, 0);
        assertEquals(1234, right.velocity, 0);
        s.feed(true);
        assertEquals(0, feed.power, 0);
        long t = System.nanoTime() / 1000000;
        gate.sample(t + 20, 1000, 1234, 20, 20);
        gate.sample(t + 220, 1000, 1234, 220, 220);
        s.feed(true);
        assertEquals(1, feed.power, 0);
        feed.failStop = true;
        try {
            s.stop();
            fail();
        } catch (IllegalStateException expected) {
        }
        assertEquals(0, left.velocity, 0);
        assertEquals(0, right.velocity, 0);
        assertFalse(gate.permit(true));
    }
}
