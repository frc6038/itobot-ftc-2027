package org.firstinspires.ftc.teamcode.mechanisms.shooter;

import static org.junit.Assert.*;

import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.junit.Test;

import java.lang.reflect.Proxy;

public class ShooterSubsystemTest {
    private long ms;

    static class Motor {
        double velocity, power;
        boolean failStop, failStart, enabled = true, modeOk = true, pidf = true;
        int position, zeroTargets;

        DcMotorEx mock() {
            return (DcMotorEx)
                    Proxy.newProxyInstance(
                            getClass().getClassLoader(),
                            new Class<?>[] {DcMotorEx.class},
                            (proxy, method, args) -> {
                                switch (method.getName()) {
                                    case "getMode":
                                        return modeOk
                                                ? DcMotorEx.RunMode.RUN_USING_ENCODER
                                                : DcMotorEx.RunMode.RUN_WITHOUT_ENCODER;
                                    case "getPIDFCoefficients":
                                        com.qualcomm.robotcore.hardware.PIDFCoefficients gains =
                                                new com.qualcomm.robotcore.hardware
                                                        .PIDFCoefficients();
                                        if (pidf) gains.p = 1; // Synthetic readback only.
                                        return gains;
                                    case "isMotorEnabled":
                                        return enabled;
                                    case "getVelocity":
                                        return velocity;
                                    case "getCurrentPosition":
                                        return position;
                                    case "setVelocity":
                                        velocity = (double) args[0];
                                        if (velocity == 0) zeroTargets++;
                                        else if (failStart) throw new IllegalStateException();
                                        return null;
                                    case "setPower":
                                        power = (double) args[0];
                                        if (failStop) throw new IllegalStateException();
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
        ShooterSubsystem s =
                new ShooterSubsystem(left.mock(), right.mock(), feed.mock(), gate, () -> ms, false);
        s.trial();
        assertEquals(1000, left.velocity, 0);
        assertEquals(1234, right.velocity, 0);
        s.feed(true);
        assertEquals(0, feed.power, 0);
        ms = left.position = right.position = 20;
        s.update();
        ms = left.position = right.position = 220;
        s.update();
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
        assertEquals(1, left.zeroTargets);
        assertEquals(1, right.zeroTargets);
        assertFalse(gate.permit(true));
    }

    @Test
    public void disabledProfileAndMissingPidfCannotSpin() {
        for (boolean disabled : new boolean[] {false, true}) {
            Motor l = new Motor(), r = new Motor(), f = new Motor();
            l.pidf = disabled;
            ShooterSubsystem s =
                    new ShooterSubsystem(
                            l.mock(),
                            r.mock(),
                            f.mock(),
                            new SpeedGate(1000, 1100),
                            () -> ms,
                            disabled);
            s.trial();
            assertFalse(s.gate.fault.isEmpty());
            assertFalse(s.feed(true));
            assertEquals(0, f.power + l.velocity + r.velocity, 0);
        }
    }

    @Test
    public void oneMotorFailsToStartBothAreZeroed() {
        Motor l = new Motor(), r = new Motor(), f = new Motor();
        r.failStart = true;
        ShooterSubsystem s =
                new ShooterSubsystem(
                        l.mock(), r.mock(), f.mock(), new SpeedGate(1000, 1100), () -> ms, false);
        assertThrows(IllegalStateException.class, s::trial);
        assertEquals(0, l.velocity + r.velocity + f.power, 0);
        assertFalse(s.gate.fault.isEmpty());
    }

    @Test
    public void liveFeederCutsOnDipAndDoesNotSurviveModeLoss() {
        Motor l = new Motor(), r = new Motor(), f = new Motor();
        ShooterSubsystem s =
                new ShooterSubsystem(
                        l.mock(), r.mock(), f.mock(), new SpeedGate(1000, 1100), () -> ms, false);
        s.trial();
        for (int t : new int[] {20, 220, 240, 260, 450, 470, 490}) {
            ms = l.position = r.position = t;
            r.velocity = t == 240 ? 900 : 1100;
            if (t == 490) l.modeOk = false;
            s.update();
            if (t == 240 || t == 490) assertEquals(0, f.power, 0);
            assertEquals(t == 220 || t == 470, s.feed(true));
        }
        assertFalse(s.gate.fault.isEmpty());
        assertEquals(0, l.velocity + r.velocity + f.power, 0);
    }
}
