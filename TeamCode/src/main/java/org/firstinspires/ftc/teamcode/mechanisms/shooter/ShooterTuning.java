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
    private int lp, rp, n;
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
            if (checking) verified = false;
            released = false;
            closed = gamepad1.y;
            volts = ShooterSubsystem.voltage(hardwareMap);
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
                l.setPower(checking ? .15 : POWER);
                r.setPower(checking ? .15 : POWER);
            }
        }
        if (running
                && (!arm
                        || buttons != 1
                        || !(checking ? gamepad1.x : closed ? gamepad1.y : gamepad1.a)
                        || gamepad1.b
                        || now - start >= 10000)) stopRun();
        double a = l.getVelocity(), b = r.getVelocity();
        if (running) {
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
                } else if (checking) {
                    verified = true;
                    result = "Positive feedback. Confirm physical directions.";
                    stopRun();
                }
                lp = x;
                rp = y;
                lastSample = now;
            }
            if (a == 0 || b == 0) n = 0;
            if (running && now - start >= 1500 && a > 0 && b > 0) {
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
        telemetry.addData("Start V / active", "%.2f / %b", volts, running);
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

    private void stopRun() {
        running = false;
        released = false;
        shooter.stop();
    }

    public void stop() {
        if (shooter != null) stopRun();
    }
}
