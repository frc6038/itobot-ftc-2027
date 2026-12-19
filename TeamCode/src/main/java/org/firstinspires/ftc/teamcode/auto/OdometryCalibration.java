package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.*;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.control.RevImuHeadingSource;
import org.firstinspires.ftc.teamcode.drive.*;
import org.firstinspires.ftc.teamcode.localization.Pose2d;
import org.firstinspires.ftc.teamcode.math.AngleMath;

import java.util.Locale;

/** Raw measurements are usable before wheel scale is known. No distance inferred from time. */
@TeleOp(name = "ITOBOT: Odometry Calibration", group = "Diagnostics")
public final class OdometryCalibration extends OpMode {
    private final Calibration c = new Calibration();
    private RevMecanumDriveIO drive;
    private RevImuHeadingSource imu;
    private EncoderPose pose;
    private WheelSpeeds output = WheelSpeeds.STOP;
    private long start, last, pressed, lastLog, lastDisplay;
    private double yaw, turn, voltage = Double.NaN;
    private int[] origin, prior, check;
    private DriveSnapshot snapshot;
    private long checkTime;
    private boolean initialized;
    private int lastActive;
    private long loops, peakNs;
    private int active;
    private boolean released, done;
    private String fault = "";
    private static final String TAG = "ITOBOT_ODOMETRY";

    public void init() {
        drive = new RevMecanumDriveIO(hardwareMap);
        imu = new RevImuHeadingSource(hardwareMap);
        if (c.odometryReady()) pose = new EncoderPose(new Pose2d(0, 0, Math.PI / 2), c);
        telemetry.addLine(
                "Clear area. Release all, then hold LB+RB + D-pad. X 20%, A 25%. B stops.");
    }

    public void start() {
        snapshot = new DriveSnapshot(hardwareMap, 4);
        start = System.nanoTime();
    }

    public void loop() {
        if (done) return;
        try {
            step();
        } catch (RuntimeException e) {
            stop();
            throw e;
        }
    }

    private void step() {
        long now = System.nanoTime();
        int n =
                (gamepad1.dpad_up ? 1 : 0)
                        + (gamepad1.dpad_down ? 1 : 0)
                        + (gamepad1.dpad_left ? 1 : 0)
                        + (gamepad1.dpad_right ? 1 : 0);
        int key = gamepad1.dpad_up ? 1 : gamepad1.dpad_down ? -1 : gamepad1.dpad_right ? 2 : -2;
        if (n == 0 && !gamepad1.left_bumper && !gamepad1.right_bumper && !gamepad1.b)
            released = true;
        boolean held = gamepad1.left_bumper && gamepad1.right_bumper && !gamepad1.b && n == 1;
        if (!held || key != active || now - pressed >= 1500000000L) {
            if (active != 0) drive.stop();
            active = 0;
        }
        if (held && released && origin != null) {
            active = key;
            pressed = now;
            released = false;
        }
        double h = imu.checkedHeadingRadians(now);
        int[] ticks = snapshot.read(drive);
        long ns = System.nanoTime();
        if (origin == null) {
            origin = ticks.clone();
            prior = ticks.clone();
            check = ticks.clone();
            yaw = h;
            last = ns;
        }
        if (active != lastActive) {
            checkTime = ns;
            System.arraycopy(ticks, 0, check, 0, 4);
            lastActive = active;
        } else if (active != 0 && ns - checkTime >= 400000000L) {
            fault = rawFault(check, ticks, c.layout, active);
            checkTime = ns;
            System.arraycopy(ticks, 0, check, 0, 4);
        }
        long dt = ns - last;
        double dh = AngleMath.normalizeRadians(h - yaw);
        if (!Double.isFinite(h)
                || Math.abs(dh) > Math.PI / 2
                || initialized && dt <= 0
                || dt > 500000000L) fault = "Invalid IMU or loop gap";
        initialized = true;
        turn += dh;
        loops++;
        peakNs = Math.max(peakNs, dt);
        if (active != 0 && ns - pressed >= 1500000000L) active = 0;
        if (pose != null) {
            pose.sample(ns, ticks, h, output);
            if (!pose.valid) fault = pose.fault;
        }
        if (ns - start >= 60000000000L && fault.isEmpty()) fault = "Session limit";
        if (!fault.isEmpty()) {
            done = true;
            active = 0;
        }
        double p = gamepad1.a ? .25 : gamepad1.x ? .20 : .15;
        double f = Math.abs(active) == 1 ? p * active : 0,
                r = Math.abs(active) == 2 ? p * active / 2 : 0;
        WheelSpeeds next = AutoDrive.mix(f, r);
        boolean changed =
                output.frontLeft != next.frontLeft || output.frontRight != next.frontRight;
        boolean coast = false;
        for (int i = 0; i < c.layout.count; i++) {
            double power = i % 2 == 0 ? output.frontLeft : output.frontRight;
            if (power == 0 && Math.abs((long) (ticks[i] - prior[i])) > 1) coast = true;
        }
        output = next;
        drive.setAutonomousWheelSpeeds(output);
        if (drive.forwardLimited() || drive.forwardUnobserved()) {
            fault = "Front guard";
            done = true;
            drive.stop();
        }
        boolean valid = pose != null && pose.valid;
        Pose2d xy = valid ? pose.getPose() : null;
        if (ns - lastDisplay >= 200000000L || done) {
            double v = Double.POSITIVE_INFINITY;
            for (VoltageSensor sensor : hardwareMap.voltageSensor)
                v = Math.min(v, sensor.getVoltage());
            voltage = Double.isFinite(v) ? v : Double.NaN;
            telemetry.addData("Layout", c.layout);
            if (ns > start)
                telemetry.addData(
                        "Mean Hz / max loop ms",
                        "%.1f %.2f",
                        loops * 1e9 / (ns - start),
                        peakNs / 1e6);
            telemetry.addData(
                    "Total FL FR RL RR (raw)",
                    "%d %d %d %d",
                    ticks[0] - origin[0],
                    ticks[1] - origin[1],
                    ticks[2] - origin[2],
                    ticks[3] - origin[3]);
            telemetry.addData(
                    "Turn deg / FL-RL ticks / loop ms",
                    "%.2f %d %.1f",
                    Math.toDegrees(turn),
                    (ticks[0] - origin[0]) - (ticks[2] - origin[2]),
                    dt / 1e6);
            telemetry.addData(
                    "Pose m / fault", valid ? xy.xMeters + " / " + xy.yMeters : "RAW ONLY");
            telemetry.addData("F / R / V / fault", "%.2f %.2f %.2f %s", f, r, voltage, fault);
            lastDisplay = ns;
        }
        if (changed || ns - lastLog >= 50000000L || done) {
            RobotLog.ii(
                    TAG,
                    String.format(
                            Locale.US,
                            "ns=%d ms=%d layout=%s used=%s raw=%d,%d,%d,%d delta=%d,%d,%d,%d"
                                + " yaw=%.6f dh=%.6f total=%.6f F=%.3f R=%.3f xy=%.5f,%.5f"
                                + " v=%.4f,%.4f w=%.4f pairTicks=%d pairMps=%.4f yawResidual=%.4f"
                                + " coastMotion=%b V=%.2f loopMs=%.3f loops=%d maxMs=%.3f fault=%s",
                            ns,
                            (ns - start) / 1000000,
                            c.layout,
                            c.layout.count == 3 ? "FL,FR,RL" : "FL,FR,RL,RR",
                            ticks[0],
                            ticks[1],
                            ticks[2],
                            ticks[3],
                            ticks[0] - prior[0],
                            ticks[1] - prior[1],
                            ticks[2] - prior[2],
                            ticks[3] - prior[3],
                            h,
                            dh,
                            turn,
                            f,
                            r,
                            valid ? xy.xMeters : Double.NaN,
                            valid ? xy.yMeters : Double.NaN,
                            valid ? pose.vx : Double.NaN,
                            valid ? pose.vy : Double.NaN,
                            valid ? pose.omega : Double.NaN,
                            (ticks[0] - prior[0]) - (ticks[2] - prior[2]),
                            valid ? pose.pairMps : Double.NaN,
                            valid ? pose.yawResidual : Double.NaN,
                            coast,
                            voltage,
                            dt / 1e6,
                            loops,
                            peakNs / 1e6,
                            fault));
            lastLog = ns;
        }
        last = ns;
        System.arraycopy(ticks, 0, prior, 0, 4);
        yaw = h;
        if (done) stop();
    }

    static String rawFault(int[] previous, int[] current, Calibration.Layout layout, int key) {
        for (int i = 0; i < layout.count; i++) {
            int direction = Integer.signum(key) * (Math.abs(key) == 2 && i % 2 == 1 ? -1 : 1);
            long response = (long) (current[i] - previous[i]) * direction;
            if (response < 2)
                return new String[] {"FL", "FR", "RL", "RR"}[i]
                        + (response <= -2 ? " reversed" : " insufficient movement");
        }
        return "";
    }

    public void stop() {
        done = true;
        try {
            if (drive != null) drive.stop();
        } finally {
            if (snapshot != null) snapshot.close();
        }
    }
}
