package org.firstinspires.ftc.teamcode.opmode.diagnostic;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.vision.TargetObservation;
import org.firstinspires.ftc.teamcode.vision.VisionPortalVisionIO;

@TeleOp(name = "ITOBOT Diag: Vision", group = "ITOBOT Diagnostics")
public final class VisionDiagnostic extends OpMode {
    private VisionPortalVisionIO vision;
    private String alliance = "NONE";

    @Override
    public void init() {
        vision = new VisionPortalVisionIO(hardwareMap);
        telemetry.addLine("AprilTag target-relative diagnostic ready.");
    }

    @Override
    public void loop() {
        if (gamepad1.dpad_left) alliance = "RED";
        else if (gamepad1.dpad_right) alliance = "BLUE";
        TargetObservation target = vision.getLatestTarget();
        long now = System.nanoTime();
        TargetObservation selected = vision.getScorableTarget(alliance, now);
        telemetry.addData("D-pad left RED / right BLUE", alliance);
        telemetry.addData("Eligible CELL", selected.visible ? selected.identity : "NONE");
        if (selected.visible) telemetry.addData("Eligible m / degrees / age ms", "%.3f / %.2f / %.1f",
                selected.rangeMeters, Math.toDegrees(selected.bearingRadians),
                (now - selected.timestampNanos) / 1e6);
        telemetry.addData("Visible", target.visible);
        if (target.visible) {
            telemetry.addData("Target", target.identity);
            telemetry.addData("Range (m)", "%.2f", target.rangeMeters);
            telemetry.addData("Bearing (deg)", "%.1f", Math.toDegrees(target.bearingRadians));
            telemetry.addData("Yaw (deg)", "%.1f", Math.toDegrees(target.yawRadians));
        }
        telemetry.update();
    }

    @Override
    public void stop() {
        if (vision != null) {
            vision.close();
        }
    }
}
