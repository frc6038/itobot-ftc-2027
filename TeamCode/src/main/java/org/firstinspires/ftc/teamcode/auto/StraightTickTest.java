package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.control.RevImuHeadingSource;
import org.firstinspires.ftc.teamcode.drive.RevMecanumDriveIO;
import org.firstinspires.ftc.teamcode.drive.WheelSpeeds;

import java.util.Locale;

/** One operator-held straight run. No metric pose, path or mechanism commands. */
@Autonomous(name = "ITOBOT: Straight Tick Test", group = "Diagnostics")
public final class StraightTickTest extends OpMode {
    private RevMecanumDriveIO drive;
    private RevImuHeadingSource imu;
    private DriveSnapshot snapshot;
    private AutoSession session;
    private final MotionPrimitive.Straight run = new MotionPrimitive.Straight();
    private WheelSpeeds output = WheelSpeeds.STOP;
    private boolean released;
    private long report;

    public void init() {
        session = AutoSession.open(this);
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
            session.sample("Straight/" + run.state, now, ticks, yaw, imu.yawRateRadiansPerSecond(),
                    wheels, output, "ticks=" + run.position);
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
                System.nanoTime(), run.sign * MotionPrimitive.Straight.TARGET, run.position,
                run.sign * MotionPrimitive.Straight.TARGET - run.position, run.yaw, -run.turn, run.speed,
                run.travel[0], run.travel[1], run.travel[2], output.frontLeft, output.frontRight, run.state);
        if (run.done && session != null) session.finish(msg);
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
}
