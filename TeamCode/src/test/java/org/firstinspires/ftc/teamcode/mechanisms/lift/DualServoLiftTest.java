package org.firstinspires.ftc.teamcode.mechanisms.lift;

import com.qualcomm.robotcore.hardware.PwmControl.PwmRange;
import com.qualcomm.robotcore.hardware.ServoControllerEx;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import org.firstinspires.ftc.teamcode.config.RobotConfig.Lift;
import org.junit.Test;

import java.lang.reflect.Proxy;

import static org.firstinspires.ftc.teamcode.mechanisms.lift.DualServoLift.Selection.*;
import static org.junit.Assert.*;

public class DualServoLiftTest {
    // Real SDK ServoImplEx applies direction and scaling before reaching this fake hub.
    private static final class Hub {
        int writes;
        double position;
        boolean enabled, broken;
        PwmRange range;
        final ServoControllerEx controller = (ServoControllerEx) Proxy.newProxyInstance(
                ServoControllerEx.class.getClassLoader(), new Class<?>[]{ServoControllerEx.class},
                (proxy, method, args) -> {
                    switch (method.getName()) {
                        case "forgetLastKnownPosition": return null;
                        case "getConnectionInfo": return "hub";
                        case "setServoType": return null;
                        case "setServoPwmRange": range = (PwmRange) args[1]; return null;
                        case "getServoPwmRange": return range;
                        case "isServoPwmEnabled": return enabled;
                        case "setServoPwmDisable": enabled = false; return null;
                        case "setServoPosition":
                            if (broken) throw new IllegalStateException("offline");
                            position = (double) args[1];
                            writes++;
                            enabled = true;
                            return null;
                        default: throw new AssertionError(method.getName());
                    }
                });
        ServoImplEx servo(int port) { return new ServoImplEx(controller, port, null); }
    }

    public static final class Rig {
        private final Hub left = new Hub(), right = new Hub();
        public final DualServoLift lift = new DualServoLift(left.servo(0), right.servo(0),
                Lift.LEFT_REVERSED, Lift.RIGHT_REVERSED);

        public void assertOutputs(int writes, double logical) {
            assertEquals("", lift.fault());
            assertEquals(writes, left.writes);
            assertEquals(writes, right.writes);
            assertEquals(logical, left.position, 0);
            assertEquals(1 - logical, right.position, 0);
            assertEquals(500 + 2000 * logical, lift.pulseUs(0), 0);
            assertEquals(2500 - 2000 * logical, lift.pulseUs(1), 0);
        }
    }

    private final Rig rig = new Rig();
    private final Hub left = rig.left, right = rig.right;
    private final DualServoLift lift = rig.lift;

    @Test public void rejectsDuplicatePhysicalPortAndWrongPort() {
        assertThrows(IllegalArgumentException.class,
                () -> new DualServoLift(left.servo(0), left.servo(0), false, true));
        assertThrows(IllegalArgumentException.class,
                () -> new DualServoLift(left.servo(0), right.servo(1), false, true));
    }

    @Test public void initConfirmationAndRelativeInputCannotWriteBeforeReference() {
        lift.checkPwm();
        lift.reference(LEFT);
        lift.confirmHardware();
        lift.reference(LEFT);
        lift.start();
        lift.adjust(LEFT, 5);
        lift.record(LEFT, true);
        lift.reference(BOTH);
        assertTrue(Double.isNaN(lift.endpoint(0, true)));
        assertEquals(0, left.writes + right.writes);
        assertNull(left.range);
        assertNull(right.range);
    }

    @Test public void unconfirmedVariantRemainsLockedAfterStart() {
        lift.start();
        lift.confirmHardware();
        lift.reference(LEFT);
        assertNull(left.range);
        assertEquals(0, left.writes);
    }

    @Test public void independentReferenceAndClampingUsePhysicalPulseDirection() {
        lift.confirmHardware();
        lift.start();
        lift.reference(LEFT);
        assertEquals(0.5, left.position, 0);
        assertEquals(500, left.range.usPulseLower, 0);
        assertEquals(2500, left.range.usPulseUpper, 0);
        lift.adjust(LEFT, 120);
        assertEquals(1, left.position, 0);
        assertEquals(0, right.writes);
        lift.reference(RIGHT);
        lift.adjust(RIGHT, -120);
        assertEquals(1, right.position, 0);
        assertEquals(2500, lift.pulseUs(1), 0);
        lift.adjust(RIGHT, 45);
        assertEquals(0.75, right.position, 0);
        assertEquals(2000, lift.pulseUs(1), 0);
        assertEquals(180, lift.angle(0), 0);
    }

    @Test public void configurableReversalIsAppliedOnce() {
        DualServoLift swapped = new DualServoLift(left.servo(0), right.servo(0), true, false);
        swapped.confirmHardware();
        swapped.start();
        swapped.reference(LEFT);
        swapped.reference(RIGHT);
        swapped.adjust(LEFT, 45);
        swapped.adjust(RIGHT, 45);
        assertEquals(.25, left.position, 0);
        assertEquals(.75, right.position, 0);
    }

    @Test public void directTestRequiresFreshInputAfterStart() {
        lift.confirmHardware();
        lift.updateDirect(true, false);
        lift.startDirect(true, false);
        lift.updateDirect(true, false);
        lift.updateDirect(true, true);
        lift.updateDirect(false, true);
        lift.updateDirect(false, false);
        assertEquals(0, left.writes + right.writes);
        assertNull(left.range);
        assertNull(right.range);
        lift.updateDirect(false, true);
        assertEquals(1, left.writes);
        assertEquals(1, right.writes);
    }

    @Test public void directButtonsWriteEndpointsOnceAndHoldOnNeutralOrConflict() {
        lift.confirmHardware();
        lift.startDirect(false, false);
        lift.updateDirect(false, false);
        lift.updateDirect(true, true);
        assertEquals(0, left.writes + right.writes);
        lift.updateDirect(true, false);
        assertEquals(180, lift.angle(0), 0);
        assertEquals(180, lift.angle(1), 0);
        assertEquals(1, left.position, 0);
        assertEquals(0, right.position, 0);
        assertEquals(2500, lift.pulseUs(0), 0);
        assertEquals(500, lift.pulseUs(1), 0);
        lift.updateDirect(true, false);
        lift.updateDirect(true, true);
        lift.updateDirect(false, false);
        assertEquals(1, left.writes);
        assertEquals(1, right.writes);
        lift.updateDirect(false, true);
        assertEquals(0, lift.angle(0), 0);
        assertEquals(0, lift.angle(1), 0);
        assertEquals(0, left.position, 0);
        assertEquals(1, right.position, 0);
        assertEquals(2, left.writes);
        assertEquals(2, right.writes);
    }

    @Test public void directModeDetectsPwmLossEvenWhileHolding() {
        lift.confirmHardware();
        lift.startDirect(false, false);
        lift.updateDirect(true, false);
        right.enabled = false;
        lift.updateDirect(false, false);
        assertFalse(lift.fault().isEmpty());
        assertFalse(left.enabled);
        lift.updateDirect(false, true);
        assertEquals(1, left.writes);
    }

    @Test public void wrongRightRangeBlocksBothBeforeChangingTheTarget() {
        lift.confirmHardware();
        lift.startDirect(false, false);
        lift.updateDirect(true, false);
        right.range = new PwmRange(600, 2400);
        lift.updateDirect(false, true);
        assertFalse(lift.fault().isEmpty());
        assertFalse(left.enabled || right.enabled);
        assertEquals(1, left.writes);
        assertEquals(1, right.writes);
        assertEquals(180, lift.angle(0), 0);
    }

    @Test public void directLeftWriteFailureNeverCommandsRight() {
        lift.confirmHardware();
        lift.startDirect(false, false);
        left.broken = true;
        lift.updateDirect(false, true);
        assertFalse(lift.fault().isEmpty());
        assertEquals(0, right.writes);
        assertFalse(left.enabled || right.enabled);
    }

    @Test public void directPartialWriteDisablesBothAndLatchesFault() {
        lift.confirmHardware();
        lift.startDirect(false, false);
        right.broken = true;
        lift.updateDirect(true, false);
        assertFalse(lift.fault().isEmpty());
        assertFalse(left.enabled || right.enabled);
        right.broken = false;
        lift.updateDirect(false, true);
        assertEquals(1, left.writes);
        assertEquals(0, right.writes);
    }

    private void calibrate() {
        lift.confirmHardware();
        lift.start();
        lift.reference(LEFT);
        lift.adjust(LEFT, 60);
        lift.record(LEFT, true);
        lift.adjust(LEFT, -120);
        lift.record(LEFT, false);
        lift.reference(RIGHT);
        lift.adjust(RIGHT, -30);
        lift.record(RIGHT, true);
        lift.adjust(RIGHT, 80);
        lift.record(RIGHT, false);
    }

    @Test public void independentSpansAndOppositeSignsShareProgress() {
        calibrate();
        lift.adjust(BOTH, 60);
        assertEquals(90, lift.angle(0), 1e-8);
        assertEquals(100, lift.angle(1), 1e-8);
        lift.adjust(BOTH, 200);
        assertEquals(150, lift.angle(0), 1e-8);
        assertEquals(60, lift.angle(1), 1e-8);
        lift.adjust(BOTH, -200);
        assertEquals(30, lift.angle(0), 1e-8);
        assertEquals(140, lift.angle(1), 1e-8);
    }

    @Test public void pairedCenterIsExplicitAndMismatchedProgressCannotCauseJump() {
        calibrate();
        lift.reference(BOTH);
        assertEquals(90, lift.angle(0), 0);
        assertEquals(90, lift.angle(1), 0);
        int count = left.writes + right.writes;
        lift.adjust(BOTH, 1);
        assertEquals(count, left.writes + right.writes);
    }

    @Test public void partialWriteFaultDisablesBothAndBlocksFurtherWrites() {
        calibrate();
        right.broken = true;
        lift.adjust(BOTH, 5);
        assertFalse(lift.fault().isEmpty());
        assertFalse(left.enabled || right.enabled);
        int count = left.writes;
        lift.reference(BOTH);
        lift.adjust(BOTH, 5);
        assertEquals(count, left.writes);
    }

    @Test public void pwmLossOnOneHubStopsPair() {
        calibrate();
        left.enabled = false;
        lift.checkPwm();
        assertFalse(lift.fault().isEmpty());
        assertFalse(right.enabled);
    }
}
