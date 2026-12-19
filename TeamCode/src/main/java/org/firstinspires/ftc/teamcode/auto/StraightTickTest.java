package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.control.RevImuHeadingSource;
import org.firstinspires.ftc.teamcode.drive.AutoDrive;
import org.firstinspires.ftc.teamcode.drive.RevMecanumDriveIO;
import org.firstinspires.ftc.teamcode.drive.WheelSpeeds;
import org.firstinspires.ftc.teamcode.math.AngleMath;

import java.util.Locale;

/** One operator-held straight run. No metric pose, path or mechanism commands. */
@Autonomous(name = "ITOBOT: Straight Tick Test", group = "Diagnostics")
public final class StraightTickTest extends OpMode {
    private RevMecanumDriveIO drive;
    private RevImuHeadingSource imu;
    private DriveSnapshot snapshot;
    private final Run run = new Run();
    private WheelSpeeds output = WheelSpeeds.STOP;
    private boolean released;
    private long report;

    public void init() {
        drive = new RevMecanumDriveIO(hardwareMap);
        imu = new RevImuHeadingSource(hardwareMap);
        telemetry.addLine("Clear both directions. After START release controls, then hold LB+RB + up/down. B abort.");
    }

    public void start() {
        snapshot = new DriveSnapshot(hardwareMap, 3);
    }

    private int direction() {
        if (!gamepad1.left_bumper || !gamepad1.right_bumper
                || gamepad1.dpad_up == gamepad1.dpad_down) return 0;
        return gamepad1.dpad_up ? 1 : -1;
    }

    public void loop() {
        if (run.done) return;
        try {
            if (!gamepad1.left_bumper && !gamepad1.right_bumper
                    && !gamepad1.dpad_up && !gamepad1.dpad_down) released = run.ready;
            int request = direction();
            if (gamepad1.b || run.sign != 0 && request != run.sign) {
                finish("Operator abort");
                return;
            }
            double yaw = imu.checkedHeadingRadians(System.nanoTime());
            int[] ticks = snapshot.read(drive);
            long now = System.nanoTime();
            WheelSpeeds wheels = run.step(now, ticks, yaw, released ? request : 0);
            if (!run.ready) released = false;
            if (run.ready && !released) run.state = "Release both bumpers and D-pad";
            if (run.done || gamepad1.b || request != direction() && run.sign != 0) {
                finish(run.done ? run.state : "Operator abort");
                return;
            }
            drive.setAutonomousWheelSpeeds(wheels);
            if (drive.forwardLimited() || drive.forwardUnobserved()) {
                finish("Front guard");
                return;
            }
            output = wheels;
            if (now - report >= 50_000_000L) {
                status();
                report = now;
            }
        } catch (RuntimeException e) {
            finish(e.toString());
            throw e;
        }
    }

    private void status() {
        String msg = String.format(Locale.US,
                "ns=%d target=%d actual=%.1f error=%.1f yaw=%.5f headingError=%.5f tps=%.1f"
                        + " travel=%d,%d,%d left=%.4f right=%.4f state=%s",
                System.nanoTime(), run.sign * Run.TARGET, run.position,
                run.sign * Run.TARGET - run.position, run.yaw, -run.turn, run.speed,
                run.travel[0], run.travel[1], run.travel[2], output.frontLeft, output.frontRight, run.state);
        RobotLog.ii("ITOBOT_ODOMETRY", "StraightTick " + msg);
        telemetry.addLine(msg);
        telemetry.update();
    }

    private void finish(String reason) {
        run.end(reason);
        stop();
        status();
        requestOpModeStop();
    }

    public void stop() {
        try {
            if (drive != null) drive.stop();
            output = WheelSpeeds.STOP;
        } finally {
            if (snapshot != null) snapshot.close();
        }
        if (!run.done) {
            run.end("FTC STOP");
            status();
        }
    }

    static final class Run {
        // Provisional diagnostic limits only. See docs/straight-tick-test.md.
        static final int TARGET = 400;
        private final int[] prior = new int[3], travel = new int[3], checkpoint = new int[3];
        private long last, start, stillSince, checkTime;
        private boolean initialized, braking;
        int sign;
        boolean done, ready;
        double position, speed, yaw, turn;
        String state = "Release controls, wait still, then hold LB+RB + up/down";

        WheelSpeeds end(String reason) {
            done = true;
            state = reason;
            return WheelSpeeds.STOP;
        }

        WheelSpeeds step(long now, int[] ticks, double heading, int request) {
            if (done) return WheelSpeeds.STOP;
            if (ticks == null || ticks.length != 3 || !Double.isFinite(heading))
                return end("Invalid sensors");
            if (!initialized) {
                System.arraycopy(ticks, 0, prior, 0, prior.length);
                last = stillSince = now;
                yaw = heading;
                initialized = true;
                return WheelSpeeds.STOP;
            }
            double dt = (now - last) * 1e-9;
            last = now;
            double dh = AngleMath.normalizeRadians(heading - yaw);
            yaw = heading;
            if (dt <= 0 || dt > .1 || Math.abs(dh) > 5 * dt + .015)
                return end("Loop gap or IMU jump");
            if (Math.abs(dh) > .002) stillSince = now;
            double old = position;
            int pairDelta = 0;
            for (int i = 0; i < prior.length; i++) {
                int delta = ticks[i] - prior[i];
                prior[i] = ticks[i];
                if (Math.abs((long) delta) > 2800 * dt + 2) return end("Encoder jump " + i);
                if (i == 0) pairDelta += delta;
                if (i == 2) pairDelta -= delta;
                if (delta != 0) stillSince = now;
                if (sign != 0) travel[i] += delta;
            }
            if (Math.abs(pairDelta) > 1500 * dt + 4) return end("FL/RL rate mismatch");
            if (sign == 0) {
                ready = now - stillSince >= 250_000_000L;
                state = ready ? "Ready: hold LB+RB + up/down" : "Release controls and wait still";
                if (request == 0) return WheelSpeeds.STOP;
                if (!ready || Math.abs(request) != 1) return end("Invalid start");
                sign = request;
                start = checkTime = now;
                state = "Drive";
            } else {
                if (request != sign) return end("Operator abort");
                turn += dh;
            }
            position = (travel[0] + 2.0 * travel[1] + travel[2]) / 4;
            speed += dt / (.07 + dt) * ((position - old) / dt - speed);
            double remaining = TARGET - sign * position;
            if (now - start >= 4_000_000_000L || remaining < -100) return end("Travel limit");
            if (Math.abs(turn) > Math.toRadians(10)) return end("Heading limit");
            if (Math.abs(travel[0] - travel[2]) > 60) return end("FL/RL mismatch");
            for (int n : travel) if (sign * n < -5) return end("Reversed encoder");
            if (!braking && now - checkTime >= (checkTime == start ? 600_000_000L : 400_000_000L)) {
                for (int i = 0; i < travel.length; i++) {
                    int motion = sign * (travel[i] - checkpoint[i]);
                    if (motion < 2) return end("Stall or reversed encoder " + i);
                    checkpoint[i] = travel[i];
                }
                checkTime = now;
            }
            double v = Math.max(0, sign * speed);
            double brakeDistance = v * v / (2 * 1700) + .05 * v;
            if (!braking && remaining <= Math.max(4, brakeDistance)) {
                braking = true;
                stillSince = now;
                state = "Settling";
            }
            if (braking) {
                if (now - stillSince >= 250_000_000L)
                    return end(Math.abs(remaining) <= 40 && Math.abs(turn) <= Math.toRadians(3)
                            ? "Settled" : "Outside provisional tolerance");
                return WheelSpeeds.STOP;
            }
            double ramp = (now - start) * 1e-9 * .75;
            double power = Math.min(ramp, Math.min(.30, .18 + remaining * .001));
            double correction = Math.max(-.05, Math.min(.05, .7 * turn));
            correction = Math.copySign(Math.min(Math.abs(correction), power / 3), correction);
            return AutoDrive.mix(sign * Math.min(power, .30 - Math.abs(correction)), correction);
        }
    }
}
