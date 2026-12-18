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
    private boolean released;
    private String result = "Release controls";

    public void init() {
        io = new RevMecanumDriveIO(hardwareMap);
        imu = new RevImuHeadingSource(hardwareMap);
        Calibration c = new Calibration();
        pose =
                new EncoderPose(
                        new Pose2d(0, 0, Math.PI / 2),
                        c.forwardMetersPerTick,
                        c.lateralMetersPerTick,
                        c.maxTicksPerSecond);
        telemetry.addLine(
                "Raise chassis. Hold both bumpers + X FL / Y FR / A RL / B RR. Release to stop.");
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
                for (int i = 0; i < 4; i++)
                    if (i != selected && end[i] != origin[i]) crossed = true;
                result =
                        names[selected]
                                + ": "
                                + delta
                                + (crossed
                                        ? " check idle channels / wiring"
                                        : delta == 0
                                                ? " no response"
                                                : delta < 0 ? " REVERSED" : " positive");
                selected = -1;
            }
            int[] ticks = io.positions();
            double yaw = imu.checkedHeadingRadians(now);
            pose.sample(now, ticks, yaw);
            if (released && arm && wheel >= 0 && selected < 0) {
                selected = wheel;
                released = false;
                start = now;
                origin = ticks;
                io.setWheelSpeeds(
                        new WheelSpeeds(
                                wheel == 0 ? .15 : 0,
                                wheel == 1 ? .15 : 0,
                                wheel == 2 ? .15 : 0,
                                wheel == 3 ? .15 : 0));
            }
            for (int i = 0; i < 4; i++)
                telemetry.addData(
                        names[i],
                        "expected %s, actual %d ticks / %+.1f ticks/s",
                        i == selected ? "+" : "idle",
                        ticks[i],
                        io.velocity(i));
            telemetry.addData("Last pulse", result);
            telemetry.addData("Yaw deg", Math.toDegrees(yaw));
            telemetry.addData(
                    "XY in",
                    pose.valid ? Route.inches(pose.getPose()).toString() : "Uncalibrated/invalid");
            telemetry.addData("V", ShooterSubsystem.voltage(hardwareMap));
        } catch (RuntimeException e) {
            stop();
            throw e;
        }
    }

    public void stop() {
        if (io != null) io.stop();
    }
}
