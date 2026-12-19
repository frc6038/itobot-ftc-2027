package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.*;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.control.RevImuHeadingSource;
import org.firstinspires.ftc.teamcode.drive.*;
import org.firstinspires.ftc.teamcode.localization.Pose2d;
import org.firstinspires.ftc.teamcode.math.AngleMath;

import java.util.Locale;

/** Raw measurements are usable before wheel scale is known. No distance inferred from time. */
@TeleOp(name = "ITOBOT: Odometry Calibration", group = "Diagnostics")
public final class OdometryCalibration extends OpMode {
    private static final Calibration.Layout LAYOUT = Calibration.Layout.THREE_WHEEL_IMU_RR_EXCLUDED;
    private final Calibration c = new Calibration();
    private RevMecanumDriveIO drive;
    private RevImuHeadingSource imu;
    private EncoderPose pose;
    private WheelSpeeds output = WheelSpeeds.STOP;
    private long start, last, lastLog, lastDisplay, lastMotion;
    private double yaw, turn, voltage = Double.NaN;
    private int[] origin, prior;
    private DriveSnapshot snapshot;
    private final double[] tps = new double[LAYOUT.count];
    private final Controls controls = new Controls();
    private boolean initialized;
    private int currentMotor;
    private final boolean[] unsupported = new boolean[4];
    private long loops, peakNs;
    private boolean done;
    private String fault = "";
    private static final String TAG = "ITOBOT_ODOMETRY";

    public void init() {
        drive = new RevMecanumDriveIO(hardwareMap);
        if (c.layout != LAYOUT) {
            fault = "Unsupported encoder layout: " + c.layout;
            stop();
            telemetry.addLine(fault);
            RobotLog.ee(TAG, fault);
            return;
        }
        imu = new RevImuHeadingSource(hardwareMap);
        if (c.odometryReady()) pose = new EncoderPose(new Pose2d(0, 0, Math.PI / 2), c);
        telemetry.addLine(
                "Clear area. D-pad up/down at rest. Center sticks. Left Y drive, right X turn. B stops.");
    }

    public void start() {
        if (done) return;
        snapshot = new DriveSnapshot(hardwareMap, LAYOUT.count);
        lastMotion = start = System.nanoTime();
    }

    public void loop() {
        if (done) {
            telemetry.addData("Stopped", fault);
            return;
        }
        try {
            step();
        } catch (RuntimeException e) {
            fault = e.toString();
            stop();
            RobotLog.ee(TAG, "ns=%d fault=%s", System.nanoTime(), fault);
            throw e;
        }
    }

    private void step() {
        long now = System.nanoTime();
        double forward = Controls.axis(-gamepad1.left_stick_y);
        double rotation = Controls.axis(gamepad1.right_stick_x);
        boolean neutral = forward == 0 && rotation == 0;
        boolean brake = gamepad1.b;
        if (brake || neutral && output != WheelSpeeds.STOP) drive.stop();
        String previousInhibit = controls.inhibit;
        String previousWarning = controls.warning;
        double h = imu.checkedHeadingRadians(now);
        int[] ticks = snapshot.read(drive);
        long ns = System.nanoTime();
        if (origin == null) {
            origin = ticks.clone();
            prior = ticks.clone();
            yaw = h;
            last = ns;
        }
        for (int i = 0; i < ticks.length; i++) {
            tps[i] = drive.velocity(i);
            if (!Double.isFinite(tps[i])) fault = "Invalid encoder velocity " + i;
            if (ticks[i] != prior[i] || tps[i] != 0 || output != WheelSpeeds.STOP) lastMotion = ns;
        }
        long dt = ns - last;
        double dh = AngleMath.normalizeRadians(h - yaw);
        if (!Double.isFinite(h)) fault = "Invalid or stale IMU heading";
        else if (Math.abs(dh) > Math.PI / 2) fault = "IMU discontinuity";
        else if (initialized && dt <= 0 || dt > 500000000L) fault = "Invalid loop interval";
        initialized = true;
        turn += dh;
        loops++;
        peakNs = Math.max(peakNs, dt);
        int select = (gamepad1.dpad_up ? 1 : 0) - (gamepad1.dpad_down ? 1 : 0);
        WheelSpeeds next = controls.update(forward, rotation, brake || gamepad1.b,
                ns - lastMotion >= 200_000_000L, select);
        next = controls.checkMotion(ns, ticks, output, next);
        if (pose != null && fault.isEmpty()) {
            pose.sample(ns, ticks, h, output);
            if (!pose.valid) {
                controls.inhibit = pose.fault;
                next = WheelSpeeds.STOP;
                // Start a new local measurement only after the operator centers the sticks.
                if (neutral && !brake && !gamepad1.b) {
                    pose = new EncoderPose(new Pose2d(0, 0, Math.PI / 2), c);
                    RobotLog.ii(TAG, "ns=%d event=POSE_RESET reason=%s", ns, controls.inhibit);
                    controls.inhibit = "";
                }
            }
        }
        boolean wasMoving = output != WheelSpeeds.STOP;
        done = !fault.isEmpty();
        boolean coast = false;
        for (int i = 0; i < ticks.length; i++) {
            double power = i % 2 == 0 ? output.frontLeft : output.frontRight;
            if (power == 0 && Math.abs((long) (ticks[i] - prior[i])) > 1) coast = true;
        }
        output = done ? WheelSpeeds.STOP : next;
        if (done) drive.stop();
        else drive.setAutonomousWheelSpeeds(output);
        if (!done && (drive.forwardLimited() || drive.forwardUnobserved())) {
            controls.inhibit = drive.forwardUnobserved()
                    ? "Front distance unavailable" : "Front collision guard";
            drive.stop();
            output = WheelSpeeds.STOP;
        }
        boolean moving = output != WheelSpeeds.STOP;
        boolean changed = wasMoving != moving;
        String event = changed ? (moving ? "START" : "STOP") : "SAMPLE";
        double left = output.frontLeft, right = output.frontRight;
        double f = (left + right) / 2, r = (left - right) / 2;
        double rate = imu.yawRateRadiansPerSecond();
        boolean statusChanged = !previousInhibit.equals(controls.inhibit)
                || !previousWarning.equals(controls.warning);
        boolean valid = pose != null && pose.valid && fault.isEmpty()
                && controls.warning.isEmpty() && controls.inhibit.isEmpty();
        Pose2d xy = valid ? pose.getPose() : null;
        if (statusChanged || loops == 1 || ns - lastDisplay >= 200000000L || done) {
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
                    "Total FL FR RL (raw)",
                    "%d %d %d",
                    ticks[0] - origin[0],
                    ticks[1] - origin[1],
                    ticks[2] - origin[2]);
            telemetry.addData(
                    "Turn deg / FL-RL ticks / loop ms",
                    "%.2f %d %.1f",
                    Math.toDegrees(turn),
                    (ticks[0] - origin[0]) - (ticks[2] - origin[2]),
                    dt / 1e6);
            telemetry.addData(
                    "Pose m / fault", valid ? xy.xMeters + " / " + xy.yMeters : "RAW ONLY");
            telemetry.addData("F / R / V / fault", "%.2f %.2f %.2f %s", f, r, voltage, fault);
            telemetry.addData("Limit / L / R", "%.0f%% %.3f %.3f", controls.limit() * 100, left, right);
            telemetry.addData("FL FR RL ticks/s", "%.1f %.1f %.1f", tps[0], tps[1], tps[2]);
            telemetry.addData("Yaw / rate (rad, rad/s)", "%.3f %.3f", h, rate);
            telemetry.addData("Warning", controls.warning);
            telemetry.addData("Inhibit (release B, center sticks)", controls.inhibit);
            telemetry.addData("Front guard", RobotConfig.Safety.FRONT_TOF_VERIFIED
                    ? "Enabled" : "Disabled: ToF unverified");
            lastDisplay = ns;
        }
        if (changed || statusChanged || ns - lastLog >= 50000000L || done) {
            // One current transaction per log sample, rotating FL, FR, RL, RR.
            int motor = currentMotor;
            currentMotor = (motor + 1) % 4;
            double amps = Double.NaN;
            if (!unsupported[motor] && !done) {
                try {
                    amps = drive.currentAmps(motor);
                    if (amps < 0) amps = Double.NaN;
                } catch (UnsupportedOperationException ignored) {
                    unsupported[motor] = true;
                }
            }
            RobotLog.ii(
                    TAG,
                    String.format(
                            Locale.US,
                            "ns=%d ms=%d layout=%s used=%s raw=%d,%d,%d delta=%d,%d,%d"
                                + " event=%s limit=%.2f left=%.5f right=%.5f tps=%.1f,%.1f,%.1f"
                                + " yawRateRadS=%.5f motor=%d amps=%.3f"
                                + " yaw=%.6f dh=%.6f total=%.6f F=%.3f R=%.3f xy=%.5f,%.5f"
                                + " v=%.4f,%.4f w=%.4f pairTicks=%d pairMps=%.4f yawResidual=%.4f"
                                + " coastMotion=%b V=%.2f loopMs=%.3f loops=%d maxMs=%.3f"
                                + " warning=%s inhibit=%s fault=%s",
                            ns,
                            (ns - start) / 1000000,
                            c.layout,
                            "FL,FR,RL",
                            ticks[0],
                            ticks[1],
                            ticks[2],
                            ticks[0] - prior[0],
                            ticks[1] - prior[1],
                            ticks[2] - prior[2],
                            event, controls.limit(), left, right, tps[0], tps[1], tps[2],
                            rate, motor, amps,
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
                            controls.warning, controls.inhibit, fault));
            lastLog = ns;
        }
        last = ns;
        updatePrior(ticks, prior);
        yaw = h;
        if (done) stop();
    }

    static void updatePrior(int[] ticks, int[] prior) {
        if (ticks.length != LAYOUT.count || prior.length != ticks.length)
            throw new IllegalArgumentException("Expected FL, FR, RL encoder snapshots");
        System.arraycopy(ticks, 0, prior, 0, ticks.length);
    }

    static final class Controls {
        private static final double[] LIMITS = {.2, .3, .4, .6, .8, 1};
        private int index = 1, previousSelect;
        String inhibit = "Center sticks before driving";
        String warning = "";
        private final String[] weak = {"", "", ""};

        static double axis(double value) {
            return Math.abs(value) <= .05 ? 0 : value;
        }

        double limit() { return LIMITS[index]; }

        private final long[] checkTime = new long[LAYOUT.count];
        private final int[] check = new int[LAYOUT.count];

        WheelSpeeds checkMotion(long ns, int[] ticks, WheelSpeeds output, WheelSpeeds next) {
            for (int i = 0; i < ticks.length; i++) {
                double oldPower = i == 1 ? output.frontRight : output.frontLeft;
                double power = i == 1 ? next.frontRight : next.frontLeft;
                boolean due = ns - checkTime[i] >= 400_000_000L;
                if (due && oldPower != 0) checkResponse(i, check[i], ticks[i], oldPower);
                if (power == 0 && !weak[i].isEmpty() && inhibit.isEmpty()) setWarning(i, "");
                if (due || Math.signum(power) != Math.signum(oldPower)) {
                    checkTime[i] = ns;
                    check[i] = ticks[i];
                }
            }
            return inhibit.isEmpty() ? next : WheelSpeeds.STOP;
        }

        private void checkResponse(int i, int previous, int current, double power) {
            String reason = rawFault(previous, current, i, power);
            // Allow one weak response window at low demand. Persistent stalls still stop.
            if (inhibit.isEmpty() && !reason.isEmpty() && (Math.abs(power) > LIMITS[0]
                    || signedTicks(previous, current, power) <= -2 || !weak[i].isEmpty())) {
                inhibit = reason;
            }
            setWarning(i, reason);
        }

        private void setWarning(int i, String reason) {
            if (weak[i].equals(reason)) return;
            weak[i] = reason;
            warning = "";
            for (String message : weak) {
                if (!message.isEmpty()) warning += (warning.isEmpty() ? "" : ", ") + message;
            }
        }

        WheelSpeeds update(double forward, double rotation, boolean brake,
                           boolean stationary, int select) {
            boolean neutral = forward == 0 && rotation == 0;
            if (!brake && neutral && stationary && previousSelect == 0)
                index = Math.max(0, Math.min(LIMITS.length - 1, index + select));
            previousSelect = select;
            if (brake) inhibit = "B stop";
            else if (neutral) {
                inhibit = warning = "";
                java.util.Arrays.fill(weak, "");
            }
            if (neutral || !inhibit.isEmpty()) return WheelSpeeds.STOP;
            WheelSpeeds w = AutoDrive.mix(forward, rotation);
            double l = w.frontLeft * limit(), r = w.frontRight * limit();
            return new WheelSpeeds(l, r, l, r);
        }
    }

    private static long signedTicks(int previous, int current, double power) {
        return (long) (current - previous) * (power > 0 ? 1 : -1);
    }

    static String rawFault(int previous, int current, int i, double power) {
        long response = signedTicks(previous, current, power);
        if (response >= 2) return "";
        return new String[] {"FL", "FR", "RL"}[i]
                + (response <= -2 ? " reversed" : " insufficient movement");
    }

    public void stop() {
        done = true;
        try {
            if (drive != null) drive.stop();
            if (output != WheelSpeeds.STOP) {
                output = WheelSpeeds.STOP;
                RobotLog.ii(TAG, "ns=%d event=STOP left=0 right=0 fault=%s", System.nanoTime(), fault);
            }
        } finally {
            if (snapshot != null) snapshot.close();
        }
    }
}
