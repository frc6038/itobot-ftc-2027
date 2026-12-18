package org.firstinspires.ftc.teamcode.mechanisms.shooter;

import static com.qualcomm.robotcore.hardware.DcMotor.RunMode.*;

import static org.firstinspires.ftc.teamcode.config.RobotConfig.Shooter.*;

import com.qualcomm.robotcore.eventloop.opmode.*;
import com.qualcomm.robotcore.hardware.*;

import org.firstinspires.ftc.teamcode.config.RobotConfig;

@TeleOp(name = "ITOBOT: Shooter RPM Tuning", group = "Diagnostics")
public final class ShooterTuning extends OpMode {
    private ShooterSubsystem shooter;
    private boolean released, running, closed, checking, verified;
    private long start, window, lastSample;
    private int lp, rp, n, passed;
    private long lastWindowSample;
    private double minVolts;
    private double sumL, sumR, minL, minR, maxL, maxR, peakL, peakR, volts;
    private String result = "No measurement";

    public void init() {
        hardwareMap.get(DcMotorEx.class, RobotConfig.Intake.NAME).setPower(0);
        shooter = new ShooterSubsystem(hardwareMap, false);
    }

    public void loop() {
        try {
            tick();
        } catch (RuntimeException e) {
            stop();
            throw e;
        }
    }

    private void tick() {
        long now = System.nanoTime() / 1000000;
        boolean arm = gamepad1.left_bumper && gamepad1.right_bumper;
        DcMotorEx l = shooter.left, r = shooter.right;
        int buttons = (gamepad1.x ? 1 : 0) + (gamepad1.a ? 1 : 0) + (gamepad1.y ? 1 : 0);
        if (!gamepad1.left_bumper && !gamepad1.right_bumper && buttons == 0 && !gamepad1.b)
            released = true;
        if (released
                && arm
                && buttons == 1
                && !running
                && !gamepad1.b
                && (verified || gamepad1.x)
                && shooter.gate.fault.isEmpty()) {
            checking = gamepad1.x;
            if (checking) {
                if (passed == 2) passed = 0;
                verified = false;
            }
            released = false;
            closed = gamepad1.y;
            if (closed && (!SpeedGate.validTarget(LEFT_TPS) || !SpeedGate.validTarget(RIGHT_TPS))) {
                result = "Set both trial targets in ticks/s before Y";
                return;
            }
            minVolts = volts = ShooterSubsystem.voltage(hardwareMap);
            if (!Double.isFinite(volts)) {
                result = "Missing battery reading";
                return;
            }
            start = lastSample = now;
            peakL = peakR = 0;
            n = 0;
            lp = l.getCurrentPosition();
            rp = r.getCurrentPosition();
            running = true;
            result = "Waiting for stability";
            if (closed) {
                l.setMode(RUN_USING_ENCODER);
                r.setMode(RUN_USING_ENCODER);
                shooter.trial();
            } else {
                l.setMode(RUN_WITHOUT_ENCODER);
                r.setMode(RUN_WITHOUT_ENCODER);
                l.setPower(checking ? (passed == 0 ? .15 : 0) : POWER);
                r.setPower(checking ? (passed == 1 ? .15 : 0) : POWER);
            }
        }
        if (running
                && (!arm
                        || buttons != 1
                        || !(checking ? gamepad1.x : closed ? gamepad1.y : gamepad1.a)
                        || gamepad1.b
                        || now - start >= 10000)) stopRun();
        // Remove power before checking the pulse outcome. Read velocity before braking.
        double a = l.getVelocity(), b = r.getVelocity();
        if (running && checking && now - start >= RESPONSE_MS) {
            stopRun();
            int dl = l.getCurrentPosition() - lp, dr = r.getCurrentPosition() - rp;
            if (pulsePassed(passed, dl, dr, a, b)) {
                verified = ++passed == 2;
                result =
                        verified
                                ? "Both passed. Confirm directions."
                                : "Left passed. Release, X for right.";
            } else {
                result = "Check direction/crossed channels. Repeat X from left.";
                passed = 0;
            }
        }
        if (running) {
            double v = ShooterSubsystem.voltage(hardwareMap);
            if (!Double.isFinite(v)) {
                result = "Voltage feedback lost";
                stopRun();
                return;
            }
            minVolts = Math.min(minVolts, v);
            if (closed) {
                shooter.update();
                if (!shooter.gate.fault.isEmpty()) {
                    result = shooter.gate.fault;
                    stopRun();
                }
            }
            peakL = Math.max(a, peakL);
            peakR = Math.max(b, peakR);
            if (!Double.isFinite(a + b) || a < 0 || b < 0) {
                verified = false;
                result = "Invalid or reversed";
                stopRun();
            } else if (now - lastSample >= RESPONSE_MS) {
                int x = l.getCurrentPosition(), y = r.getCurrentPosition();
                if (x - lp <= 0 || y - rp <= 0 || a == 0 || b == 0) {
                    verified = false;
                    result = "Check encoders";
                    stopRun();
                }
                lp = x;
                rp = y;
                lastSample = now;
            }
            if (a == 0 || b == 0) n = 0;
            if (running
                    && !checking
                    && now - start >= 1500
                    && a > 0
                    && b > 0
                    && now - lastWindowSample >= 20) {
                if (now - lastWindowSample >= RESPONSE_MS) n = 0;
                lastWindowSample = now;
                if (n == 0) {
                    window = now;
                    minL = maxL = a;
                    minR = maxR = b;
                    sumL = sumR = 0;
                }
                minL = Math.min(minL, a);
                maxL = Math.max(maxL, a);
                minR = Math.min(minR, b);
                maxR = Math.max(maxR, b);
                sumL += a;
                sumR += b;
                n++;
                if (maxL - minL > 2 * TOLERANCE * minL || maxR - minR > 2 * TOLERANCE * minR) n = 0;
                else if (now - window >= 1500 && n >= 10) {
                    result =
                            String.format(
                                    "%s L/R %.1f / %.1f ticks/s, p-p %.1f / %.1f, n=%d",
                                    closed ? "Trial" : "Candidate",
                                    sumL / n,
                                    sumR / n,
                                    maxL - minL,
                                    maxR - minR,
                                    n);
                    n = 0;
                }
            }
        }
        telemetry.addLine(
                "Unload. Release all. Hold both bumpers + X pulse, A baseline or Y trial. B"
                        + " stops.");
        telemetry.addData("X test", passed == 1 ? "RIGHT" : "LEFT");
        telemetry.addData("Start / min V / active", "%.2f / %.2f / %b", volts, minVolts, running);
        telemetry.addData(
                "Flywheel RPM (NaN = unknown gearing)",
                "%.1f / %.1f",
                SpeedGate.flywheelRpm(a, LEFT_TICKS_PER_FLYWHEEL_REV),
                SpeedGate.flywheelRpm(b, RIGHT_TICKS_PER_FLYWHEEL_REV));
        telemetry.addData(
                "L/R motors",
                "%s %s / %s %s",
                l.getMotorType().getName(),
                l.getDirection(),
                r.getMotorType().getName(),
                r.getDirection());
        telemetry.addData("Ticks L/R", "%d / %d", l.getCurrentPosition(), r.getCurrentPosition());
        telemetry.addData("Live / peak ticks/s", "%.1f %.1f / %.1f %.1f", a, b, peakL, peakR);
        telemetry.addData("Encoder pulse passed", verified);
        telemetry.addData("Window", result);
        if (closed) shooter.show(telemetry);
        else shooter.showController(telemetry);
    }

    static boolean pulsePassed(int channel, int dl, int dr, double l, double r) {
        return Double.isFinite(l)
                && Double.isFinite(r)
                && (channel == 0
                        ? dl > 0 && dr == 0 && l > 0 && r == 0
                        : channel == 1 && dr > 0 && dl == 0 && r > 0 && l == 0);
    }

    private void stopRun() {
        running = false;
        released = false;
        shooter.stop();
    }

    public void stop() {
        if (shooter != null) stopRun();
    }
}
