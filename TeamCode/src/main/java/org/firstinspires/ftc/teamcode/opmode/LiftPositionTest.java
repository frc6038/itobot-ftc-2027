package org.firstinspires.ftc.teamcode.opmode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.config.RobotConfig.Lift;
import org.firstinspires.ftc.teamcode.mechanisms.lift.DualServoLift;
import org.firstinspires.ftc.teamcode.mechanisms.lift.DualServoLift.Selection;

import java.util.Locale;

@TeleOp(name = "ITOBOT: Lift Position Test", group = "ITOBOT")
public final class LiftPositionTest extends OpMode {
    private DualServoLift lift;
    private Selection selected = Selection.LEFT;
    private String initFault;
    private long previousTime;
    private boolean confirmationReady, released, showConfig;
    private boolean rb, l3, r3, a, b, up, down, right, left;

    @Override public void init() {
        try {
            lift = new DualServoLift(hardwareMap);
            lift.checkPwm();
        } catch (RuntimeException error) {
            initFault = error.toString();
            lift = null;
        }
        display();
    }

    @Override public void init_loop() {
        if (!gamepad1.a && !gamepad1.b) confirmationReady = true;
        if (lift != null && confirmationReady && gamepad1.a && gamepad1.b) {
            lift.confirmHardware();
        }
        display();
    }

    @Override public void start() {
        if (lift != null) lift.start();
        previousTime = System.nanoTime();
        released = false;
        rememberButtons();
    }

    @Override public void loop() {
        long now = System.nanoTime();
        double dt = Math.min(0.05, (now - previousTime) * 1e-9);
        previousTime = now;
        if (lift != null) {
            lift.checkPwm();
            if (!released) {
                released = !gamepad1.x && !gamepad1.y && !gamepad1.left_stick_button
                        && !gamepad1.dpad_up && !gamepad1.dpad_down
                        && !gamepad1.dpad_left && !gamepad1.dpad_right;
            } else if (lift.isVerified() && lift.fault().isEmpty()) {
                controls(dt);
            }
        }
        rememberButtons();
        display();
    }

    private void controls(double dt) {
        if (gamepad1.right_stick_button && !r3) showConfig = !showConfig;
        if (gamepad1.x || gamepad1.y) {
            if (gamepad1.x != gamepad1.y) {
                double rate = gamepad1.left_bumper ? Lift.FINE_DEGREES_PER_SECOND : Lift.DEGREES_PER_SECOND;
                lift.adjust(selected, (gamepad1.x ? 1 : -1) * rate * dt);
            }
            return;
        }
        if (gamepad1.right_bumper && !rb) {
            selected = selected == Selection.LEFT ? Selection.RIGHT
                    : selected == Selection.RIGHT ? Selection.BOTH : Selection.LEFT;
        } else if (gamepad1.left_stick_button && !l3) {
            lift.reference(selected);
        } else if (gamepad1.dpad_up || gamepad1.dpad_down || gamepad1.dpad_right || gamepad1.dpad_left) {
            if (gamepad1.dpad_up != gamepad1.dpad_down) {
                if (gamepad1.dpad_up && !up) lift.adjust(selected, 5);
                if (gamepad1.dpad_down && !down) lift.adjust(selected, -5);
            } else if (gamepad1.dpad_right != gamepad1.dpad_left) {
                if (gamepad1.dpad_right && !right) lift.adjust(selected, 1);
                if (gamepad1.dpad_left && !left) lift.adjust(selected, -1);
            }
        } else if (gamepad1.a != gamepad1.b && ((gamepad1.a && !a) || (gamepad1.b && !b))) {
            lift.record(selected, gamepad1.a);
        }
    }

    private void rememberButtons() {
        rb = gamepad1.right_bumper;
        l3 = gamepad1.left_stick_button;
        r3 = gamepad1.right_stick_button;
        a = gamepad1.a;
        b = gamepad1.b;
        up = gamepad1.dpad_up;
        down = gamepad1.dpad_down;
        right = gamepad1.dpad_right;
        left = gamepad1.dpad_left;
    }

    private void display() {
        telemetry.addLine("DISCONNECT BOTH LINKAGES | Commands only, no shaft feedback");
        if (lift == null) {
            telemetry.addData("Init fault", initFault);
            return;
        }
        telemetry.addData("Selected", selected);
        telemetry.addData("Fault", lift.fault().isEmpty() ? "none" : lift.fault());
        telemetry.addLine(lift.isVerified() ? lift.hint()
                : "Locked. INIT A+B confirms both DS3230 180 deg, 500-2500 us, supply and links off");
        for (int i = 0; i < 2; i++) {
            String name = i == 0 ? Lift.LEFT_NAME : Lift.RIGHT_NAME;
            telemetry.addData(name, lift.hardware(i));
            telemetry.addData(name + " command", lift.command(i));
            for (boolean raising : new boolean[]{true, false}) {
                double angle = lift.endpoint(i, raising);
                String key = (i == 0 ? "LEFT" : "RIGHT") + (raising ? "_UP" : "_DOWN");
                String value = Double.isNaN(angle) ? "unset" : String.format(Locale.US, "%.3f deg", angle);
                if (showConfig && Double.isFinite(angle)) {
                    value += String.format(Locale.US, " / %.6f", angle / 180);
                }
                telemetry.addData(key, value);
            }
        }
        telemetry.addLine("RB select | L3 center | X/Y +/- | LB fine | D-pad +/-5 or +/-1");
        telemetry.addLine("A/B confirm UP/DOWN and direction | R3 normalized configuration");
    }

    // STOP deliberately sends no position or PWM command.
}
