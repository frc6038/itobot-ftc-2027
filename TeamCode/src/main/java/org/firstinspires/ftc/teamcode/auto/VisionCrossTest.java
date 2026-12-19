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

import org.firstinspires.ftc.vision.VisionPortal.CameraState;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.opencv.core.Mat;

import java.util.Arrays;
import java.util.Locale;

@Autonomous(name = "ITOBOT: Vision Cross Test", group = "Diagnostics")
public class VisionCrossTest extends OpMode {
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
    VisionCross cross;
    private AutoSession session;
    private int[] counts;
    private WheelSpeeds applied = WheelSpeeds.STOP;
    void result() {}
    String setup() { return ""; }
    private TargetObservation raw = TargetObservation.NONE;
    private long report;
    private double yaw, fps, loopMs, peakMs, readMs;
    private long openedAt, lastLoop, startAt, capture;
    private CameraState sdk;
    private WheelSpeeds requested = WheelSpeeds.STOP;
    private String cameraError;
    private final FrameMonitor monitor = new FrameMonitor();

    private static final class FrameMonitor implements VisionProcessor {
        volatile long lastCapture;
        public void init(int width, int height, CameraCalibration calibration) {}
        public Object processFrame(Mat frame, long captureTimeNanos) {
            lastCapture = captureTimeNanos;
            return null;
        }
        public void onDrawFrame(android.graphics.Canvas canvas, int width, int height,
                float scale, float density, Object context) {}
    }

    private void sampleCamera() {
        if (portal == null) return;
        sdk = portal.cameraState();
        fps = portal.fps();
        capture = monitor.lastCapture;
    }

    @Override
    public void init() {
        session = AutoSession.open(this);
        try {
            drive = new RevMecanumDriveIO(hardwareMap);
            imu = new RevImuHeadingSource(hardwareMap);
        } catch (RuntimeException e) {
            session.finish("ABORT init " + e);
            throw e;
        }
        openedAt = System.nanoTime();
        try {
            portal = new VisionPortalVisionIO(hardwareMap, Vision.CAMERA_NAME, monitor);
        } catch (RuntimeException e) {
            cameraError = "Camera initialization failed: " + e;
        }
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

    void configure() {
        cross = new VisionCross((int) settings[0], VisionCross.Frame.values()[(int) settings[1]],
                mount(3), mount(6), settings[2] / 100);
    }

    @Override
    public void init_loop() {
        int select = (gamepad1.dpad_right ? 1 : 0) - (gamepad1.dpad_left ? 1 : 0);
        int change = (gamepad1.dpad_up ? 1 : 0) - (gamepad1.dpad_down ? 1 : 0);
        boolean input = select != 0 || change != 0 || gamepad1.x;
        boolean changed = input && !pressed;
        if (changed) {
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
        if (!changed && System.nanoTime() - report < 200_000_000L) return;
        sampleCamera();
        raw = sdk == CameraState.STREAMING ? read() : TargetObservation.NONE;
        cross.corrected = cross.project(raw);
        telemetry.addLine("Provisional 400 ticks / left 90 / 400 ticks. Clear route. No verified ToF.");
        telemetry.addLine("D-pad left/right field, up/down adjust, X zero. Release LB+RB+A after START.");
        telemetry.addData("Editing " + FIELDS[field], field == 0 ? cross.id
                : field == 1 ? cross.frame.toString() : String.valueOf(settings[field]));
        telemetry.addData("Target / frame / range cm", "%s %s %.0f", cross.id, cross.frame, settings[2]);
        telemetry.addData("Cam then shooter cm/cm/deg", Arrays.toString(Arrays.copyOfRange(settings, 3, 9)));
        telemetry.addData("Camera / FPS", "%s %.1f", sdk, fps);
        telemetry.addData("Settings", cameraError == null ? cross.reason : cameraError);
        display();
        log("INIT");
    }

    final void preview() {
        sampleCamera();
        telemetry.addData("Camera / FPS", "%s %.1f", sdk, fps);
        telemetry.addData("Session", session.status);
        if (cameraError != null) telemetry.addLine(cameraError);
        if (System.nanoTime() - report >= 200_000_000L) log("INIT");
    }

    private TargetObservation read() {
        return portal.getScorableTarget(cross.id.startsWith("RED") ? "RED" : "BLUE", System.nanoTime());
    }

    @Override
    public void start() {
        drive.stop();
        raw = TargetObservation.NONE;
        cross.corrected = cross.project(raw);
        startAt = System.nanoTime();
        cross.startCameraWait(startAt);
        sampleCamera();
        if (session.failure != null || "opening".equals(session.status)) {
            finish("Logging unavailable " + session.status);
            return;
        }
        if (cross.done() || cameraError != null) {
            finish(cameraError);
            return;
        }
        session.offer("start target=" + cross.id + " settings=" + Arrays.toString(settings)
                + " driveEncoders=FL,FR,RL" + setup());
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
        if (closed) {
            if (System.nanoTime() - report >= 250_000_000L) terminal();
            return;
        }
        try {
            long begin = System.nanoTime();
            loopMs = lastLoop == 0 ? 0 : (begin - lastLoop) * 1e-6;
            lastLoop = begin;
            peakMs = Math.max(peakMs, loopMs);
            readMs = 0;
            requested = WheelSpeeds.STOP;
            if (cancelled()) {
                finish("Operator abort");
                return;
            }
            VisionCross.State previous = cross.state;
            CameraState previousSdk = sdk;
            sampleCamera();
            if (!cross.cameraReady(System.nanoTime(), sdk, fps, capture)) {
                if (cross.done()) {
                    finish(null);
                    return;
                }
                if (previousSdk != sdk || begin - report >= 200_000_000L) {
                    log("CAMERA_WAIT");
                    telemetry.addData("CAMERA_WAIT", "%s %.1f FPS %.1f/6 s", sdk, fps,
                            (begin - startAt) * 1e-9);
                    telemetry.addData("Target", cross.id);
                    telemetry.addLine("Motors stopped. Release LB+RB+A. B aborts.");
                }
                return;
            }
            if (previous == VisionCross.State.CAMERA_WAIT) log("READY");
            if (snapshot == null) {
                snapshot = new DriveSnapshot(hardwareMap, 3);
                cross.route.motion.state = "Release LB+RB+A and wait still";
            }
            int legBefore = cross.route.index;
            String phase = cross.phase();
            // No detection list reads on the navigation loop. The frame monitor remains active.
            long beforeRead = System.nanoTime();
            raw = cross.route.done ? read() : TargetObservation.NONE;
            readMs = (System.nanoTime() - beforeRead) * 1e-6;
            yaw = imu.checkedHeadingRadians(System.nanoTime());
            counts = snapshot.read(drive);
            long now = System.nanoTime();
            boolean clear = !gamepad1.left_bumper && !gamepad1.right_bumper && !gamepad1.a;
            requested = cross.step(now, counts, yaw, raw, clear, held(), gamepad1.b);
            if (cross.done()) {
                finish(null);
                return;
            }
            sampleCamera();
            if (!cross.cameraReady(System.nanoTime(), sdk, fps, capture)) {
                finish(null);
                return;
            }
            if (cancelled()) {
                finish("Operator abort");
                return;
            }
            if (cross.route.done && requested != WheelSpeeds.STOP
                    && !raw.isFresh(System.nanoTime(), Vision.MAX_TARGET_AGE_NANOS)) {
                finish("Stale target before drive commit");
                return;
            }
            if (session.failure != null || System.nanoTime() - begin >= 100_000_000L) {
                finish(session.failure != null ? "Session failure " + session.failure : "Stale control cycle");
                return;
            }
            drive.setAutonomousWheelSpeeds(requested);
            if (drive.forwardLimited() || drive.forwardUnobserved()) {
                finish("Front guard");
                return;
            }
            applied = requested;
            boolean transition = previous != cross.state || !phase.equals(cross.phase())
                    || legBefore != cross.route.index;
            if (transition || now - report >= 100_000_000L) {
                log(transition ? "TRANSITION" : "SAMPLE");
                telemetry.addData("State / waypoint", "%s %d %s", cross.state,
                        cross.route.index + 1, cross.phase());
                telemetry.addData("Camera / target", "%s %.1f FPS / %s", sdk, fps, cross.id);
                DryRoute dry = cross.route.dry;
                if (dry != null) telemetry.addData("Route / progress / error m", "%s P%d %.1f%% %.3f",
                        dry.segment, dry.path, dry.progress * 100, dry.error);
                if (cross.route.done) display();
            }
        } catch (RuntimeException e) {
            finish("Runtime failure: " + e);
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
        DryRoute dry = cross.route.dry;
        String leg = dry == null ? cross.route.leg().name() : dry.segment + "/P" + dry.path;
        double error = m instanceof MotionPrimitive.Turn ? m.sign * ((MotionPrimitive.Turn)m).angle - m.turn
                : dry == null || dry.path == 0 ? MotionPrimitive.Straight.TARGET - m.position : dry.error;
        String timing = String.format(Locale.US,
                " sdk=%s fps=%.2f startupMs=%.1f waitMs=%.1f frameMs=%.1f loopMs=%.2f peakLoopMs=%.2f"
                        + " tagReadMs=%.2f lb=%b rb=%b a=%b b=%b held=%b armed=%b reqL=%.4f reqR=%.4f",
                sdk, fps, ((cross.readyAt == 0 ? report : cross.readyAt) - openedAt) * 1e-6,
                startAt == 0 ? 0 : ((cross.readyAt == 0 ? report : cross.readyAt) - startAt) * 1e-6,
                capture == 0 ? Double.NaN : (report - capture) * 1e-6, loopMs, peakMs, readMs,
                gamepad1.left_bumper, gamepad1.right_bumper, gamepad1.a, gamepad1.b,
                held(), cross.route.active, requested.frontLeft, requested.frontRight);
        MotionPrimitive.Turn correction = cross.rotation;
        if (correction != null) {
            timing += String.format(Locale.US,
                    " visionPhase=%s visionTargetRad=%.5f visionTurnRad=%.5f rateRadS=%.4f"
                            + " demandRadS=%.4f startup=%s recovery=%s",
                    correction.state, correction.sign * correction.angle, correction.turn,
                    correction.angularRate, correction.sign * correction.demand,
                    correction.watchdog(), correction.recovery);
        }
        String line = String.format(Locale.US,
                "ns=%d event=%s state=%s leg=%d primitive=%s phase=%s ticks=%s turn=%.5f yaw=%.5f"
                + " endpointError=%.5f visionTicks=%s expected=%s id=%s ageMs=%.1f coveragePct=%.1f raw=%s"
                + " rawXYZm=%s oldXYZm=%s oldRBY=%s rawElevDeg=%.3f oldElevDeg=%.3f"
                + " frame=%s corrected=%s settingsCmDeg=%s left=%.4f right=%.4f%s reason=%s",
                report, event, cross.state, cross.route.index + 1, leg, m.state, Arrays.toString(m.travel),
                m.turn, yaw, error, Arrays.toString(cross.visionTravel), cross.id, raw.identity, raw.visible ? (report-raw.timestampNanos)*1e-6 : Double.NaN,
                raw.coveragePercent, measurement(raw), xyz(raw), xyz(cross.previousCamera),
                measurement(cross.previousCamera), Math.toDegrees(raw.elevationRadians),
                Math.toDegrees(cross.previousCamera.elevationRadians), cross.frame, measurement(cross.corrected),
                Arrays.toString(settings), cross.output.frontLeft, cross.output.frontRight, timing, cross.reason);
        String record = line + " enc=" + Arrays.toString(counts) + " imuRadS=" + imu.yawRateRadiansPerSecond()
                + " owner=" + (correction != null ? "vision-turn" : cross.route.done ? cross.state.name()
                : m.getClass().getSimpleName()) + " applied=" + applied.frontLeft + "," + applied.frontRight
                + " FLminusRL=" + (m.travel[0] - m.travel[2])
                + " visionFLminusRL=" + (cross.visionTravel[0] - cross.visionTravel[2]);
        if (dry != null) record += " mPerTick=" + dry.scale + " xyh=" + dry.x + "," + dry.y + ","
                + dry.heading + " progress=" + dry.progress + " errorM=" + dry.error;
        if ("END".equals(event)) session.finish(record);
        else session.offer(record);
        RobotLog.ii(TAG, line);
    }

    private void finish(String why) {
        if (why != null) cross.abort(why);
        // Remain inert until FTC STOP so the Driver Station retains the terminal reason.
        stop();
        terminal();
    }

    private void terminal() {
        report = System.nanoTime();
        telemetry.clearAll();
        if (cross.reason.equals("Acquisition timeout"))
            telemetry.addLine("No eligible AprilTag during acquisition");
        telemetry.addData("Result", "%s %s", cross.state, cross.reason);
        telemetry.addData("Camera / target", "%s %.1f FPS / %s", sdk, fps, cross.id);
        telemetry.addData("Session", session.status);
        DryRoute dry = cross.route.dry;
        if (dry != null && dry.path != 0)
            telemetry.addData("P / progress / error m", "%d %.1f%% %.3f", dry.path, dry.progress * 100, dry.error);
        telemetry.addLine("Motors stopped. Press FTC STOP.");
        telemetry.update();
    }

    @Override
    public void stop() {
        if (closed) return;
        closed = true;
        try {
            if (drive != null) drive.stop();
            applied = WheelSpeeds.STOP;
            if (cross != null) {
                if (!cross.done()) cross.abort("FTC STOP");
                if (cross.cameraFailed && portal != null) {
                    // USB enumeration can block. Only inspect attachment after stopping the motors.
                    try {
                        if (!portal.attached()) cross.reason = "Webcam disconnected / " + cross.reason;
                    } catch (RuntimeException e) {
                        cross.reason += " / USB status unavailable: " + e;
                    }
                }
                result();
                log("END");
            }
        } finally {
            if (session != null) session.finish("ABORT cleanup interrupted");
            try {
                if (snapshot != null) snapshot.close();
            } finally {
                if (portal != null) {
                    try {
                        portal.close();
                    } catch (RuntimeException e) {
                        RobotLog.ee(TAG, "Camera cleanup failed: %s", e);
                    }
                }
            }
        }
    }
}
