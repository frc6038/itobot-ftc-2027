package org.firstinspires.ftc.teamcode.mechanisms.lift;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl.PwmRange;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import org.firstinspires.ftc.teamcode.config.RobotConfig.Lift;

import java.util.Locale;

/** Positional lift. All angles are logical commands before SDK reversal. */
public final class DualServoLift {
    public enum Selection { LEFT, RIGHT, BOTH }

    private final ServoImplEx[] servos;
    private final double[] degrees = {Double.NaN, Double.NaN};
    private final double[] up = {Double.NaN, Double.NaN};
    private final double[] down = {Double.NaN, Double.NaN};
    private final boolean[] pwm = new boolean[2];
    private final String[] connections = new String[2];
    private boolean verified, started;
    private boolean releaseDirectButtons;
    private String fault = "";
    private String hint = "Verify hardware in INIT";

    public DualServoLift(HardwareMap map) {
        this(map.get(ServoImplEx.class, Lift.LEFT_NAME), map.get(ServoImplEx.class, Lift.RIGHT_NAME),
                Lift.LEFT_REVERSED, Lift.RIGHT_REVERSED);
    }

    DualServoLift(ServoImplEx left, ServoImplEx right, boolean reverseLeft, boolean reverseRight) {
        if (left == null || right == null || left == right
                || left.getController() == null || right.getController() == null
                || left.getPortNumber() != Lift.LEFT_SERVO_PORT
                || right.getPortNumber() != Lift.RIGHT_SERVO_PORT
                || (left.getController() == right.getController()
                    && left.getPortNumber() == right.getPortNumber())) {
            throw new IllegalArgumentException("Check lift names, controllers and ports");
        }
        servos = new ServoImplEx[] {left, right};
        left.setDirection(reverseLeft ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
        right.setDirection(reverseRight ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
        for (int i = 0; i < 2; i++) {
            ServoImplEx servo = servos[i];
            servo.scaleRange(0.0, 1.0);
            connections[i] = servo.getController().getConnectionInfo() + " port " + servo.getPortNumber()
                    + " " + servo.getDirection();
        }
    }

    public void confirmHardware() {
        if (started) return;
        verified = true;
        hint = "After START use L3 for each side";
    }

    public void start() {
        started = true;
        hint = "Use L3 for each side";
    }

    public boolean isVerified() { return verified; }
    public String fault() { return fault; }
    public String hint() { return hint; }
    public double angle(int side) { return degrees[side]; }
    public double endpoint(int side, boolean raising) { return (raising ? up : down)[side]; }

    public void startDirect(boolean x, boolean y) {
        releaseDirectButtons = x || y;
        start();
    }

    /** Shared direct TeleOp targets, independent of the calibration session's recorded angles. */
    public void updateDirect(boolean x, boolean y) {
        if (!started || !verified || !fault.isEmpty()) return;
        checkPwm();
        if (!x && !y) releaseDirectButtons = false;
        if (!fault.isEmpty() || releaseDirectButtons || x == y) return;
        double target = x ? Lift.TEST_UP : Lift.TEST_DOWN;
        if (!Double.isFinite(target) || target < 0 || target > 1) {
            fail("Invalid TeleOp lift position");
            return;
        }
        double angle = target * 180;
        if (degrees[0] == angle && degrees[1] == angle) return;
        // Verify both hubs before either servo receives a new direct target.
        if (!preparePwm(0) || !preparePwm(1)) return;
        writePosition(0, angle);
        writePosition(1, angle);
    }

    public void reference(Selection selected) {
        if (!started || !verified || !fault.isEmpty()) return;
        if (selected == Selection.BOTH && !pairReady()) return;
        if (selected != Selection.RIGHT) write(0, 90);
        if (selected != Selection.LEFT) write(1, 90);
    }

    public void adjust(Selection selected, double delta) {
        if (!started || !verified || !fault.isEmpty() || delta == 0) return;
        if (!Double.isFinite(delta)) {
            fail("Invalid angle increment");
            return;
        }
        if (selected != Selection.BOTH) {
            int i = selected.ordinal();
            if (Double.isNaN(degrees[i])) {
                hint = "Press L3 for this side first";
                return;
            }
            write(i, Math.max(0, Math.min(180, degrees[i] + delta)));
            return;
        }
        if (!pairReady()) return;
        double leftSpan = up[0] - down[0];
        double rightSpan = up[1] - down[1];
        double progress = (degrees[0] - down[0]) / leftSpan;
        double other = (degrees[1] - down[1]) / rightSpan;
        if (progress < -1e-8 || progress > 1 + 1e-8 || Math.abs(progress - other) > 1e-8) {
            hint = "Align both individually at recorded UP or DOWN first";
            return;
        }
        // The longer arc sets the step size. Both sides use the same fraction.
        double span = Math.max(Math.abs(leftSpan), Math.abs(rightSpan));
        double next = Math.max(0, Math.min(1, progress + delta / span));
        write(0, down[0] + next * leftSpan);
        write(1, down[1] + next * rightSpan);
    }

    private boolean pairReady() {
        for (int i = 0; i < 2; i++) {
            if (!Double.isFinite(up[i]) || !Double.isFinite(down[i]) || up[i] == down[i]) {
                hint = "Verify directions and record separate A/B endpoints first";
                return false;
            }
        }
        return true;
    }

    public void record(Selection selected, boolean raising) {
        if (!started || !verified || !fault.isEmpty()) return;
        if (selected == Selection.BOTH) {
            hint = "Record each side separately";
            return;
        }
        int i = selected.ordinal();
        if (!Double.isFinite(degrees[i]) || degrees[i] == endpoint(i, !raising)) {
            hint = "Use L3 and choose distinct endpoints";
            return;
        }
        (raising ? up : down)[i] = degrees[i];
        hint = selected + (raising ? "_UP" : "_DOWN") + " saved in RAM";
    }

    private void write(int i, double angle) {
        if (preparePwm(i)) writePosition(i, angle);
    }

    private boolean preparePwm(int i) {
        if (!fault.isEmpty()) return false;
        ServoImplEx servo = servos[i];
        try {
            if (Double.isNaN(degrees[i])) {
                servo.setPwmRange(new PwmRange(Lift.MIN_PULSE_US, Lift.MAX_PULSE_US));
            }
            PwmRange range = servo.getPwmRange();
            if (range.usPulseLower != Lift.MIN_PULSE_US || range.usPulseUpper != Lift.MAX_PULSE_US) {
                fail("PWM range mismatch on side " + i);
                return false;
            }
            return true;
        } catch (RuntimeException error) {
            fail("PWM setup failed on side " + i + ": " + error);
            return false;
        }
    }

    private void writePosition(int i, double angle) {
        if (!fault.isEmpty()) return;
        ServoImplEx servo = servos[i];
        try {
            servo.setPosition(angle / 180.0);
            degrees[i] = angle;
            pwm[i] = servo.isPwmEnabled();
            if (!pwm[i]) fail("PWM disabled on side " + i);
            else hint = "Holding command";
        } catch (RuntimeException error) {
            fail("Side " + i + " write failed: " + error);
        }
    }

    public void checkPwm() {
        try {
            for (int i = 0; i < 2; i++) {
                pwm[i] = servos[i].isPwmEnabled();
                if (fault.isEmpty() && !Double.isNaN(degrees[i]) && !pwm[i]) {
                    fail("PWM lost on side " + i);
                }
            }
        } catch (RuntimeException error) {
            if (fault.isEmpty()) fail("PWM status failed: " + error);
        }
    }

    private void fail(String reason) {
        fault = reason;
        for (int i = 0; i < 2; i++) {
            try {
                servos[i].setPwmDisable();
                pwm[i] = false;
            } catch (RuntimeException error) {
                fault += " / disable failed on side " + i;
            }
        }
    }

    public String hardware(int i) {
        return connections[i] + " PWM " + (pwm[i] ? "ON" : "OFF");
    }

    public double pulseUs(int i) {
        double position = degrees[i] / 180;
        if (servos[i].getDirection() == Servo.Direction.REVERSE) position = 1 - position;
        return Lift.MIN_PULSE_US + position * (Lift.MAX_PULSE_US - Lift.MIN_PULSE_US);
    }

    public String command(int i) {
        return Double.isNaN(degrees[i]) ? "No command" : String.format(Locale.US,
                "%.3f deg / %.6f / %.1f us nominal", degrees[i], degrees[i] / 180, pulseUs(i));
    }
}
