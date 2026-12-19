package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.*;

import org.firstinspires.ftc.teamcode.control.RevImuHeadingSource;
import org.firstinspires.ftc.teamcode.drive.*;
import org.firstinspires.ftc.teamcode.localization.Pose2d;
import org.firstinspires.ftc.teamcode.mechanisms.shooter.ShooterSubsystem;

@TeleOp(name = "ITOBOT: Drive Encoder Diagnostic", group = "Diagnostics")
public final class DriveEncoderDiagnostic extends OpMode {
    private RevMecanumDriveIO io;
    private RevImuHeadingSource imu;
    private EncoderPose pose;
    private final String[] names = {"FL", "FR", "RL", "RR"};
    private int[] origin;
    private int selected = -1;
    private long start;
    private long lastLogNs;
    private static final String TAG = "ITOBOT_DRIVE";
    private boolean released;
    private String result = "Release controls";

    public void init() {
        io = new RevMecanumDriveIO(hardwareMap);
        imu = new RevImuHeadingSource(hardwareMap);
        Calibration c = new Calibration();
        pose = new EncoderPose(new Pose2d(0, 0, Math.PI / 2), c);
        telemetry.addLine(
                "Raise chassis. Hold both bumpers + X FL / Y FR / A RL / B RR. Release to stop.");
    }

    static String classify(int delta, boolean crossed) {
        if (crossed) return " check idle channels / wiring";
        if (Math.abs((long) delta) < 2) return " insufficient movement / noise";
        return delta < 0 ? " REVERSED" : " positive motion only; verify travel";
    }

    public void loop() {
        try {
            int wheel = gamepad1.x ? 0 : gamepad1.y ? 1 : gamepad1.a ? 2 : gamepad1.b ? 3 : -1;
            boolean arm = gamepad1.left_bumper && gamepad1.right_bumper;
            long now = System.nanoTime();
            int pressed =
                    (gamepad1.a ? 1 : 0)
                            + (gamepad1.b ? 1 : 0)
                            + (gamepad1.x ? 1 : 0)
                            + (gamepad1.y ? 1 : 0);
            if (!gamepad1.left_bumper && !gamepad1.right_bumper && pressed == 0) released = true;
            if (pressed != 1) wheel = -1;
            if (selected >= 0 && (!arm || wheel != selected || now - start >= 700000000L)) {
                io.stop();
                int[] end = io.positions();
                int delta = end[selected] - origin[selected];
                boolean crossed = false;
                for (int i = 0; i < pose.layout.count; i++)
                    if (i != selected && end[i] != origin[i]) crossed = true;
                result = names[selected] + ": " + delta + classify(delta, crossed);
                int[] deltas = new int[4];
                for (int i = 0; i < 4; i++) {
                    deltas[i] = end[i] - origin[i];
                }

                android.util.Log.i(TAG,
                        "END wheel=" + names[selected]
                        + " elapsedMs=" + (now - start) / 1_000_000L
                        + " origin=" + java.util.Arrays.toString(origin)
                        + " end=" + java.util.Arrays.toString(end)
                        + " delta=" + java.util.Arrays.toString(deltas)
                        + " crossed=" + crossed
                        + " result=" + result);

                selected = -1;
            }
            int[] ticks = io.positions();
            double yaw = imu.checkedHeadingRadians(now);
            pose.sample(now, ticks, yaw);
            if (released && arm && wheel >= 0 && selected < 0) {
                selected = wheel;
                released = false;
                start = now;
                origin = ticks.clone();
                lastLogNs = now;

                android.util.Log.i(TAG,
                        "START wheel=" + names[wheel]
                        + " power=0.15"
                        + " origin=" + java.util.Arrays.toString(origin));
                io.setWheelSpeeds(
                        new WheelSpeeds(
                                wheel == 0 ? .15 : 0,
                                wheel == 1 ? .15 : 0,
                                wheel == 2 ? .15 : 0,
                                wheel == 3 ? .15 : 0));
            }
            double[] velocities = new double[4];

            for (int i = 0; i < 4; i++) {
                velocities[i] = io.velocity(i);
                telemetry.addData(
                        names[i],
                        "expected %s, actual %d ticks / %+.1f ticks/s",
                        i == selected ? "+" : "idle",
                        ticks[i],
                        velocities[i]);
            }
            telemetry.addData("Last pulse", result);
            telemetry.addData("Yaw deg", Math.toDegrees(yaw));
            telemetry.addData(
                    "XY in",
                    pose.valid ? Route.inches(pose.getPose()).toString() : "Uncalibrated/invalid");
            double voltage = ShooterSubsystem.voltage(hardwareMap);
            telemetry.addData("V", voltage);

            if (selected >= 0 && now - lastLogNs >= 100_000_000L) {
                int[] deltas = new int[4];

                for (int i = 0; i < 4; i++) {
                    deltas[i] = ticks[i] - origin[i];
                }

                android.util.Log.i(TAG,
                        "SAMPLE wheel=" + names[selected]
                        + " elapsedMs=" + (now - start) / 1_000_000L
                        + " ticks=" + java.util.Arrays.toString(ticks)
                        + " delta=" + java.util.Arrays.toString(deltas)
                        + " tps=" + java.util.Arrays.toString(velocities)
                        + " yawDeg=" + Math.toDegrees(yaw)
                        + " voltage=" + voltage);

                lastLogNs = now;
            }
        } catch (RuntimeException e) {
            stop();
            throw e;
        }
    }

    public void stop() {
        if (io != null) io.stop();

        if (selected >= 0) {
            android.util.Log.i(TAG,
                    "ABORT wheel=" + names[selected]);
            selected = -1;
        }
    }
}
