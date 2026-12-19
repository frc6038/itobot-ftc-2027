package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.config.RobotConfig.Vision;
import org.firstinspires.ftc.teamcode.control.RevImuHeadingSource;
import org.firstinspires.ftc.teamcode.drive.RevMecanumDriveIO;
import org.firstinspires.ftc.teamcode.drive.WheelSpeeds;
import org.firstinspires.ftc.teamcode.vision.TargetObservation;
import org.firstinspires.ftc.teamcode.vision.VisionMount;
import org.firstinspires.ftc.teamcode.vision.VisionPortalVisionIO;

import java.util.Arrays;
import java.util.Locale;

@Autonomous(name = "ITOBOT: Vision Cross Test", group = "Diagnostics")
public final class VisionCrossTest extends OpMode {
    private static final String TAG = "ITOBOT_VISION_CROSS";
    private static final String[] FIELDS = {"Target", "Frame", "Range cm (0 off)",
            "Old cam forward cm", "Old cam left cm", "Old cam yaw deg",
            "Shooter forward cm", "Shooter left cm", "Shooter yaw deg"};
    private final double[] settings = new double[9];
    private int field;
    private boolean pressed, closed;
    private VisionPortalVisionIO portal;
    private RevMecanumDriveIO drive;
    private RevImuHeadingSource imu;
    private DriveSnapshot snapshot;
    private VisionCross cross;
    private TargetObservation raw = TargetObservation.NONE;
    private long report;
    private double yaw;

    @Override
    public void init() {
        drive = new RevMecanumDriveIO(hardwareMap);
        imu = new RevImuHeadingSource(hardwareMap);
        portal = new VisionPortalVisionIO(hardwareMap);
        load(3, Vision.CAMERA_MOUNT);
        load(6, Vision.SHOOTER_MOUNT);
        configure();
    }

    private void load(int i, VisionMount mount) {
        settings[i] = mount.forward * 100;
        settings[i+1] = mount.left * 100;
        settings[i+2] = Math.toDegrees(mount.yaw);
    }

    private VisionMount mount(int i) {
        return new VisionMount(settings[i] / 100, settings[i+1] / 100, Math.toRadians(settings[i+2]));
    }

    private void configure() {
        cross = new VisionCross((int) settings[0], VisionCross.Frame.values()[(int) settings[1]],
                mount(3), mount(6), settings[2] / 100);
    }

    @Override
    public void init_loop() {
        int select = (gamepad1.dpad_right ? 1 : 0) - (gamepad1.dpad_left ? 1 : 0);
        int change = (gamepad1.dpad_up ? 1 : 0) - (gamepad1.dpad_down ? 1 : 0);
        boolean input = select != 0 || change != 0 || gamepad1.x;
        if (input && !pressed) {
            if (select != 0) field = (field + select + FIELDS.length) % FIELDS.length;
            else if (gamepad1.x) settings[field] = 0;
            else if (field <= 1) {
                int n = field == 0 ? VisionCross.IDS.length : VisionCross.Frame.values().length;
                settings[field] = (settings[field] + change + n) % n;
            } else if (field == 2) {
                double value = settings[2] + change * 5;
                settings[2] = value < 50 ? (change > 0 ? 50 : 0) : Math.min(300, value);
            } else {
                if (!Double.isFinite(settings[field])) settings[field] = 0;
                settings[field] += change * (field % 3 == 2 ? .25 : .5);
            }
            configure();
        }
        pressed = input;
        raw = read();
        cross.corrected = cross.project(raw);
        telemetry.addLine("Provisional 400 ticks / left 90 / 400 ticks. Clear route. No verified ToF.");
        telemetry.addLine("D-pad left/right field, up/down adjust, X zero. Release LB+RB+A after START.");
        telemetry.addData(FIELDS[field], settings[field]);
        telemetry.addData("Target / frame / range cm", "%s %s %.0f", cross.id, cross.frame, settings[2]);
        telemetry.addData("Cam then shooter cm/cm/deg", Arrays.toString(Arrays.copyOfRange(settings, 3, 9)));
        telemetry.addData("Camera / settings", "%b %s", portal.streaming(), cross.reason);
        display();
        if (System.nanoTime() - report >= 250_000_000L) log("INIT");
    }

    private TargetObservation read() {
        return portal.getScorableTarget(cross.id.startsWith("RED") ? "RED" : "BLUE", System.nanoTime());
    }

    @Override
    public void start() {
        if (cross.done() || !portal.streaming()) {
            if (!cross.done()) cross.abort("Camera not streaming");
            stop();
            requestOpModeStop();
            return;
        }
        snapshot = new DriveSnapshot(hardwareMap, 3);
        log("START");
    }

    private boolean held() {
        return gamepad1.left_bumper && gamepad1.right_bumper && gamepad1.a;
    }

    private boolean cancelled() {
        return gamepad1.b || cross.route.active && !held();
    }

    @Override
    public void loop() {
        if (closed) return;
        try {
            if (cancelled()) {
                finish("Operator abort");
                return;
            }
            if (!portal.streaming()) {
                finish("Camera offline");
                return;
            }
            VisionCross.State previous = cross.state;
            String phase = cross.route.motion.state;
            raw = read();
            yaw = imu.checkedHeadingRadians(System.nanoTime());
            int[] ticks = snapshot.read(drive);
            long now = System.nanoTime();
            boolean clear = !gamepad1.left_bumper && !gamepad1.right_bumper && !gamepad1.a;
            WheelSpeeds w = cross.step(now, ticks, yaw, raw, clear, held(), gamepad1.b);
            if (cross.done() || cancelled()) {
                finish(cross.done() ? null : "Operator abort");
                return;
            }
            drive.setAutonomousWheelSpeeds(w);
            if (drive.forwardLimited() || drive.forwardUnobserved()) {
                finish("Front guard");
                return;
            }
            if (previous != cross.state || !phase.equals(cross.route.motion.state)
                    || now - report >= 100_000_000L) {
                log(previous != cross.state ? "TRANSITION" : "SAMPLE");
                telemetry.addData("State / waypoint", "%s %d %s", cross.state,
                        cross.route.index + 1, cross.route.motion.state);
                display();
            }
        } catch (RuntimeException e) {
            cross.abort(e.toString());
            stop();
            throw e;
        }
    }

    private static String measurement(TargetObservation t) {
        return String.format(Locale.US, "%.3f,%.2f,%.2f", t.rangeMeters,
                Math.toDegrees(t.bearingRadians), Math.toDegrees(t.yawRadians));
    }

    private static String xyz(TargetObservation t) {
        return String.format(Locale.US, "%.4f,%.4f,%.4f", t.xMeters, t.yMeters, t.zMeters);
    }

    private void display() {
        telemetry.addData("ID / age ms / coverage pct", "%s %.1f %.0f", raw.identity,
                raw.visible ? (System.nanoTime() - raw.timestampNanos) * 1e-6 : Double.NaN, raw.coveragePercent);
        telemetry.addData("Raw XYZ m / old XYZ m", "%s / %s", xyz(raw), xyz(cross.previousCamera));
        telemetry.addData("Raw range/bearing/yaw m/deg/deg", measurement(raw));
        telemetry.addData("Old range/bearing/yaw m/deg/deg", measurement(cross.previousCamera));
        telemetry.addData("Elevation raw / old deg", "%.2f / %.2f", Math.toDegrees(raw.elevationRadians),
                Math.toDegrees(cross.previousCamera.elevationRadians));
        telemetry.addData(cross.frame + " m/deg/deg", measurement(cross.corrected));
    }

    private void log(String event) {
        report = System.nanoTime();
        MotionPrimitive m = cross.route.motion;
        MotionSequence.Leg leg = cross.route.leg();
        double error = leg.radians == 0 ? MotionPrimitive.Straight.TARGET - m.position : leg.radians - m.turn;
        RobotLog.ii(TAG, String.format(Locale.US,
                "ns=%d event=%s state=%s leg=%d primitive=%s phase=%s ticks=%s turn=%.5f yaw=%.5f"
                + " endpointError=%.5f visionTicks=%s expected=%s id=%s ageMs=%.1f coveragePct=%.1f raw=%s"
                + " rawXYZm=%s oldXYZm=%s oldRBY=%s rawElevDeg=%.3f oldElevDeg=%.3f"
                + " frame=%s corrected=%s settingsCmDeg=%s left=%.4f right=%.4f reason=%s",
                report, event, cross.state, cross.route.index + 1, leg, m.state, Arrays.toString(m.travel),
                m.turn, yaw, error, Arrays.toString(cross.visionTravel), cross.id, raw.identity, raw.visible ? (report-raw.timestampNanos)*1e-6 : Double.NaN,
                raw.coveragePercent, measurement(raw), xyz(raw), xyz(cross.previousCamera),
                measurement(cross.previousCamera), Math.toDegrees(raw.elevationRadians),
                Math.toDegrees(cross.previousCamera.elevationRadians), cross.frame, measurement(cross.corrected),
                Arrays.toString(settings), cross.output.frontLeft, cross.output.frontRight, cross.reason));
    }

    private void finish(String why) {
        if (why != null) cross.abort(why);
        stop();
        telemetry.addData("Result", "%s %s", cross.state, cross.reason);
        telemetry.update();
        requestOpModeStop();
    }

    @Override
    public void stop() {
        if (closed) return;
        closed = true;
        try {
            if (drive != null) drive.stop();
            if (cross != null) {
                if (!cross.done()) cross.abort("FTC STOP");
                log("END");
            }
        } finally {
            try {
                if (snapshot != null) snapshot.close();
            } finally {
                if (portal != null) portal.close();
            }
        }
    }
}
