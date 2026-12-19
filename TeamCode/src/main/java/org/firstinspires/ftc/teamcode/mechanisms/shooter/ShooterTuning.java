package org.firstinspires.ftc.teamcode.mechanisms.shooter;

import static org.firstinspires.ftc.teamcode.config.RobotConfig.Shooter.*;
import static org.firstinspires.ftc.teamcode.mechanisms.shooter.ShooterSubsystem.Run.*;

import com.qualcomm.robotcore.eventloop.opmode.*;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.mechanisms.shooter.ShooterSubsystem.Run;

@TeleOp(name = "ITOBOT: Shooter RPM Tuning", group = "Diagnostics")
public final class ShooterTuning extends OpMode {
    private Session session;
    private long lastLogNs;
    private Run lastLoggedRun;
    private String lastLoggedResult = "";

    public void init() {
        hardwareMap.get(DcMotorEx.class, RobotConfig.Intake.NAME).setPower(0);
        session = new Session(new ShooterSubsystem(hardwareMap, false));
        telemetry.addLine(
                "Unload. Release controls and wait for rest. LB + RB + X twice, then A or Y.");
    }

    public void loop() {
        try {
            session.tick(
                    gamepad1.left_bumper,
                    gamepad1.right_bumper,
                    gamepad1.x,
                    gamepad1.a,
                    gamepad1.y,
                    gamepad1.b);
            telemetry.addLine("Hold LB + RB + X pulse / A baseline / Y PI. B or release stops.");
            telemetry.addData(
                    "Run / rest armed / pulses passed",
                    "%s / %b / %d",
                    session.run,
                    session.armed,
                    session.passed);
            if (session.run.pulse()) telemetry.addData("Single motor command", PULSE_POWER);
            if (session.run == OFF && session.shooter.gate.fault.isEmpty()) {
                telemetry.addData(
                        "Idle right ticks / ticks/s",
                        "%d / %.1f",
                        session.idleTicks,
                        session.idleSpeed);
            }
            telemetry.addData("Result", session.result);
            telemetry.addData("Start / min V", "%.2f / %.2f", session.startV, session.minV);
            session.shooter.show(telemetry);
            Window w = session.window;
            long logNow = System.nanoTime();

            boolean changed = session.run != lastLoggedRun
                    || !session.result.equals(lastLoggedResult);

            if (changed || (session.run != OFF
                    && logNow - lastLogNs >= 100_000_000L)) {

                session.shooter.logTuningSample();

                if (changed) {
                    android.util.Log.i("ITOBOT_SHOOTER",
                        "result=" + session.result
                        + " pulses=" + session.passed);

                    if (w.complete) {
                        android.util.Log.i("ITOBOT_SHOOTER",
                            String.format(java.util.Locale.US,
                                "SUMMARY mean=%.3f pp=%.3f n=%d "
                                + "voltage=%.3f leftA=%.3f rightA=%.3f "
                                + "startV=%.3f minV=%.3f candidateFF=%.9f",
                                w.mean, w.high - w.low, w.count,
                                w.volts / w.count,
                                w.left / w.count,
                                w.right / w.count,
                                session.startV, session.minV,
                                w.candidate));
                    }
                }

                lastLogNs = logNow;
                lastLoggedRun = session.run;
                lastLoggedResult = session.result;
            }

            if (w.complete) {
                telemetry.addData(
                        "Stable mean / p-p ticks/s / n",
                        "%.2f / %.2f / %d",
                        w.mean,
                        w.high - w.low,
                        w.count);
                telemetry.addData(
                        "Mean V / left A / right A",
                        "%.2f / %.2f / %.2f",
                        w.volts / w.count,
                        w.left / w.count,
                        w.right / w.count);
                telemetry.addData(
                        "Mean RPM (NaN if unknown)",
                        "%.2f",
                        SpeedGate.flywheelRpm(w.mean, RIGHT_TICKS_PER_FLYWHEEL_REV));
                if (Double.isFinite(w.candidate))
                    telemetry.addData(
                            "Candidate FF V/(tick/s), record manually", "%.9f", w.candidate);
            }
        } catch (RuntimeException e) {
            stop();
            throw e;
        }
    }

    public void stop() {
        if (session != null) session.stop();
    }

    /** Hold-to-run state. Require a fresh release and a stationary right encoder for each test. */
    static final class Session {
        final ShooterSubsystem shooter;
        Run run = OFF;
        Window window = new Window();
        String result = "Release controls. X tests LEFT first.";
        double startV, minV;
        int passed;
        boolean armed;
        private long start, quietSince;
        private int idleTicks, initialTicks;
        private double idleSpeed;
        private boolean released;

        Session(ShooterSubsystem shooter) {
            this.shooter = shooter;
        }

        void tick(boolean lb, boolean rb, boolean x, boolean a, boolean y, boolean b) {
            long now = shooter.now();
            int count = (x ? 1 : 0) + (a ? 1 : 0) + (y ? 1 : 0);
            boolean held = lb && rb && !b && count == 1;
            if (run == OFF) {
                if (!shooter.gate.fault.isEmpty()) return;
                boolean neutral = !lb && !rb && !b && count == 0;
                int previous = idleTicks;
                idleTicks = shooter.rightPosition();
                idleSpeed = shooter.rightSpeed();
                if (!released && neutral) {
                    released = true;
                    quietSince = now;
                }
                if (!released) return;
                if (idleSpeed != 0 || idleTicks != previous) quietSince = now;
                armed = now - quietSince >= SETTLE_MS;
                if (count == 0 && !b) return;
                released = false;
                boolean canStart = armed && held;
                armed = false;
                if (!canStart || !x && passed != 2) {
                    result = "Release, wait for rest, complete both X tests.";
                    return;
                }
                if (x && passed == 2) passed = 0;
                run = x ? (passed == 0 ? LEFT_PULSE : RIGHT_PULSE) : a ? BASELINE : TRIAL;
                window = new Window();
                shooter.begin(run);
                if (!shooter.gate.fault.isEmpty()) {
                    stop();
                    return;
                }
                initialTicks = shooter.ticks;
                start = shooter.lastSampleMs();
                startV = minV = shooter.battery;
                result = run.pulse() ? "Check physical direction" : "Waiting for stable window";
                return;
            }

            long age = now - start;
            if (!held || !(run.pulse() ? x : run == BASELINE ? a : y) || age < 0) {
                if (run.pulse()) {
                    passed = 0;
                    result = "Interrupted. Repeat from LEFT.";
                } else if (!window.complete) result = "Stopped before a stable window";
                stop();
                return;
            }
            if (run.pulse() && age >= RESPONSE_MS) {
                boolean moved = shooter.gate.fresh(now) && shooter.gate.responsive;
                stop();
                int end = shooter.rightPosition();
                if (moved && end - initialTicks > 0 && end - shooter.ticks >= 0) {
                    passed++;
                    result =
                            passed == 1
                                    ? "LEFT positive. Release, next X RIGHT."
                                    : "Both positive. Confirm actual direction before A or Y.";
                } else {
                    passed = 0;
                    result = "No fresh right encoder motion. Inspect shaft and wiring.";
                }
                return;
            }
            if (age >= 10000) {
                if (!window.complete) result = "Timeout without stable window";
                stop();
                return;
            }
            shooter.update();
            if (!shooter.gate.fault.isEmpty()) {
                stop();
                return;
            }
            minV = Math.min(minV, shooter.battery);
            long sample = shooter.lastSampleMs();
            if (!run.pulse() && sample - start >= 1500 && !window.complete) {
                window.record(
                        sample,
                        shooter.gate.speed,
                        shooter.battery,
                        shooter.leftAmps,
                        shooter.rightAmps,
                        run == BASELINE);
                if (window.complete)
                    result =
                            run == BASELINE
                                    ? "Baseline recorded in RAM"
                                    : "PI trial recorded in RAM";
            }
        }

        void stop() {
            released = armed = false;
            run = OFF;
            shooter.stop();
        }
    }

    /** Freeze the first stable window. The reference duty comes from the A command. */
    static final class Window {
        long first, last;
        int count;
        boolean complete;
        double low, high, sum, volts, left, right, mean, candidate = Double.NaN;

        void record(long ms, double speed, double v, double l, double r, boolean baseline) {
            if (complete || count > 0 && ms - last < 20) return;
            if (count > 0 && ms - last >= MAX_SAMPLE_GAP_MS) count = 0;
            if (count == 0) {
                first = ms;
                low = high = speed;
                sum = volts = left = right = 0;
            }
            last = ms;
            low = Math.min(low, speed);
            high = Math.max(high, speed);
            if (!(low > 0)
                    || !Double.isFinite(high)
                    || !ShaftController.validVoltage(v)
                    || high - low > 2 * TOLERANCE * low) {
                count = 0;
                return;
            }
            count++;
            sum += speed;
            volts += v;
            left += l;
            right += r;
            if (ms - first >= 1500 && count >= 10) {
                mean = sum / count;
                if (baseline) candidate = BASELINE_POWER * (volts / count) / mean;
                complete = true;
            }
        }
    }
}
