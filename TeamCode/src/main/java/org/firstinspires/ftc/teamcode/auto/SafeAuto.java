package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.auto.SafeMission.Stage.*;
import static org.firstinspires.ftc.teamcode.config.RobotConfig.Vision.*;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.config.RobotConfig.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.intake.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.mechanisms.intake.RevIntakeIO;
import org.firstinspires.ftc.teamcode.control.RevImuHeadingSource;
import org.firstinspires.ftc.teamcode.drive.RevMecanumDriveIO;
import org.firstinspires.ftc.teamcode.drive.WheelSpeeds;
import org.firstinspires.ftc.teamcode.mechanisms.shooter.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.vision.*;

@Autonomous(name = "ITOBOT: SAFE AUTO", group = "ITOBOT")
public final class SafeAuto extends OpMode {
    private String scoringFault = "";
    private final VisionCrossTest.FrameMonitor monitor = new VisionCrossTest.FrameMonitor();
    private final VisionCross stream = new VisionCross(0, VisionCross.Frame.CAMERA,
            VisionMount.UNKNOWN, VisionMount.UNKNOWN, 0);
    private SafeCalibration calibration;
    private boolean terminal, spinning, live, lastFeed;
    private long start, report, previousCycle;
    private final MotionPrimitive.Straight rest = new MotionPrimitive.Straight();
    private boolean stationary;
    private AutoSession session;
    private SafeMission mission;
    private RevMecanumDriveIO drive;
    private RevImuHeadingSource imu;
    private DriveSnapshot snapshot;
    private ShooterSubsystem shooter;
    private IntakeSubsystem intake;
    private RevIntakeIO intakeIO;
    private int[] lastTicks;
    private VisionPortalVisionIO camera;
    private String result = "Not started";

    @Override public void init() {
        session = AutoSession.open(this);
        calibration = new SafeCalibration(AutoSession.directory());
        calibration.load();
        session.offer("driveProfile=" + calibration.source + " ticks=" + calibration.ticks
                + " mm=" + calibration.mm + " scale=" + calibration.scale + " reason=" + calibration.reason);
        try {
            drive = new RevMecanumDriveIO(hardwareMap);
            imu = new RevImuHeadingSource(hardwareMap);
            if (!calibration.reason.isEmpty()) { finish(calibration.reason); return; }
            if (calibration.pendingImport && !calibration.save(SafeCalibration.REPORTED_MM)) {
                finish(calibration.reason);
                return;
            }
        } catch (RuntimeException e) {
            finish("Hardware init: " + e);
            return;
        }
        try {
            intakeIO = new RevIntakeIO(hardwareMap);
            intake = new IntakeSubsystem(intakeIO, Intake.INTAKE_POWER,
                    Intake.OUTTAKE_POWER, Intake.TRIGGER_DEADBAND);
            shooter = new ShooterSubsystem(hardwareMap, false);
            if (!Intake.ENABLED) scoringFault = "Scoring hardware disabled";
        } catch (RuntimeException e) {
            scoringFault = "Scoring init: " + e;
            stopScoring();
        }
        try {
            camera = new VisionPortalVisionIO(hardwareMap, CAMERA_NAME, monitor);
            stream.startCameraWait(System.nanoTime());
        } catch (RuntimeException e) {
            stream.abort("Camera unavailable: " + e.getMessage());
        }
    }

    private TargetObservation observe(boolean aiming) {
        if (camera == null || stream.done()) return TargetObservation.NONE;
        try {
            long capture = monitor.lastCapture;
            live = stream.cameraReady(System.nanoTime(), camera.cameraState(), camera.fps(), capture);
            if (aiming && live) return camera.getScorableTarget("RED", System.nanoTime());
        } catch (RuntimeException e) {
            live = false;
            stream.abort("Camera unavailable: " + e.getMessage());
        }
        if (stream.done()) session.offer(stream.reason);
        return TargetObservation.NONE;
    }

    @Override public void init_loop() {
        if (terminal) { showResult(); return; }
        observe(false);
        telemetry.addData("AUTO / preload", SafeMission.PRELOAD);
        telemetry.addData("Camera", live ? "RED SCORING camera ready" : stream.done() ? stream.reason : "Opening");
        telemetry.addLine(stream.done() ? "Camera unavailable. PARK only."
                : scoringFault.isEmpty() ? "Automatic scoring / open loop 90%" : "PARK only. " + scoringFault);
        telemetry.addLine("READY - START. B abort.");
    }

    @Override public void start() {
        if (terminal) return;
        start = System.nanoTime();
        mission = new SafeMission(calibration.scale, start);
        session.offer("mode=AUTO scale=" + calibration.scale + " inventory=" + SafeMission.PRELOAD
                + " alignWindowMs=" + SafeMission.ALIGN_MS + " spinupTimeoutMs=" + SafeMission.SPINUP_TIMEOUT_MS
                + " shootWindowMs=" + SafeMission.SHOOT_MS + " scoringFault=" + scoringFault);
        if (mission.done()) { finish(null); return; }
        if (cancelled()) { finish("Operator abort"); return; }
        snapshot = new DriveSnapshot(hardwareMap, 3);
    }

    @Override public void loop() {
        if (terminal) {
            showResult();
            return;
        }
        try {
            cycle();
        } catch (RuntimeException e) {
            finish(e.toString());
        }
    }

    private boolean cancelled() {
        return gamepad1.b;
    }

    private void cycle() {
        long cycle = System.nanoTime();
        if (cancelled() || session.failure != null || cycle - start >= SafeMission.BUDGET * 1_000_000L
                || previousCycle != 0 && cycle - previousCycle >= 100_000_000L) {
            finish(cancelled() ? "Operator abort" : session.failure != null ? session.failure : "Deadline/loop gap");
            return;
        }
        previousCycle = cycle;
        int[] ticks = snapshot.read(drive);
        lastTicks = ticks;
        double yaw = imu.checkedHeadingRadians(System.nanoTime());
        if (!drive.autonomousChannelsReady() || !Double.isFinite(yaw)) {
            finish("Drive channel or IMU");
            return;
        }
        if (!stationary) {
            rest.step(System.nanoTime(), ticks, yaw, 0);
            if (rest.done) { finish(rest.state); return; }
            stationary = rest.ready;
            if (!stationary) return;
        }
        boolean tracking = mission.tracking();
        TargetObservation raw = TargetObservation.NONE;
        if (tracking || mission.stage == P1 || mission.stage == REAR_TURN) {
            raw = observe(tracking);
        }
        long now = System.nanoTime();
        if (stream.done()) scoringFault = stream.reason;
        if (spinning && scoringFault.isEmpty()) {
            try {
                if (!intakeIO.channelReady()) {
                    scoringFault = "Intake channel or overcurrent fault";
                } else {
                    shooter.update();
                    scoringFault = shooter.gate.fault;
                }
            } catch (RuntimeException e) {
                scoringFault = "Shooter I/O: " + e;
            }
        }
        if (spinning && !scoringFault.isEmpty()) {
            stopScoring();
            session.offer("scoringFaultMs=" + mission.elapsed(now) + mechanismStatus() + " reason=" + scoringFault);
        }
        boolean wasAiming = mission.stage == AIM;
        mission.step(now, ticks, yaw, raw, spinning && shooter.readyToFeed(), scoringFault);
        if (mission.done()) { finish(null); return; }
        if (spinning && (!live || !mission.prepareShooter(now))) {
            stopScoring();
        }
        long commit = System.nanoTime();
        if (cancelled() || commit - cycle >= 100_000_000L
                || mission.elapsed(commit) >= SafeMission.BUDGET) {
            finish("Operator abort or stale command");
            return;
        }
        if (mission.feed && !spinning) mission.skipScoring("Shooter unavailable during feed");
        if (spinning || mission.stage == AIM && mission.output != WheelSpeeds.STOP) {
            if (!raw.isFresh(commit, MAX_TARGET_AGE_NANOS) || mission.scoringLeft(commit) <= 0) {
                mission.skipScoring("Stale scoring command");
                stopScoring();
            }
        }
        if (spinning) {
            try {
                if (!commandFeed(shooter, intake, mission.feed))
                    scoringFault = "Feeder interlock " + shooter.gate.fault;
            } catch (RuntimeException e) {
                scoringFault = "Feed I/O: " + e;
            }
            if (!scoringFault.isEmpty()) {
                stopScoring();
                mission.skipScoring(scoringFault);
            }
        }
        if (mission.done()) { finish(null); return; }
        long beforeDrive = System.nanoTime();
        if (cancelled() || beforeDrive - cycle >= 100_000_000L
                || mission.elapsed(beforeDrive) >= SafeMission.BUDGET) {
            finish("Late drive commit or cancelled");
            return;
        }
        drive.setAutonomousWheelSpeeds(mission.output);
        if (drive.forwardLimited() || drive.forwardUnobserved()) {
            finish("Front obstacle or sensor unavailable");
            return;
        }
        // The AIM -> SPINUP edge is the only start request, after committing STOP.
        if (wasAiming && mission.stage == SPINUP) {
            long at = System.nanoTime();
            if (cancelled() || at - cycle >= 100_000_000L || mission.output != WheelSpeeds.STOP) {
                finish("Unsafe shooter start");
                return;
            }
            if (!live || !raw.isFresh(at, MAX_TARGET_AGE_NANOS) || !mission.prepareShooter(at))
                mission.skipScoring("Stale shooter start");
            else startShooter();
        }
        DryRoute r = mission.route;
        TargetObservation t = mission.vision.corrected;
        if (lastFeed != mission.feed) {
            lastFeed = mission.feed;
            session.offer("feedEdgeMs=" + mission.elapsed(now) + mechanismStatus());
        }
        session.sample(mission.stage.name(), now, ticks, yaw, imu.yawRateRadiansPerSecond(),
                mission.output, mission.output, "estimateM=" + r.x + "," + r.y + "," + r.heading
                + " elapsedMs=" + mission.elapsed(now) + " errorM=" + r.error + " target=" + t.identity
                + " corrected=" + t.rangeMeters + "," + t.bearingRadians + " ageNs=" + (now - t.timestampNanos)
                + " frontCommonTicks=" + r.frontCommonTicks
                + " direction=" + r.direction + " scrubSpreadM=" + r.scrubSpreadM
                + " scoringFault=" + scoringFault + " spinning=" + spinning + mechanismStatus()
                + " ready=" + (spinning && shooter.readyToFeed()) + " feed=" + mission.feed
                + (mission.tracking() ? " parkReserveMs=" + SafeMission.parkReserveMs(r.heading) : "")
                + " attempts=" + mission.attempts + mission.straightStatus() + " reason=" + mission.reason);
        if (now - report >= 200_000_000L) {
            report = now;
            telemetry.addData("Stage / ms", "%s / %d", mission.stage, mission.elapsed(now));
            telemetry.addData("Estimate in, IMU deg (scrub uncertain)", "%.2f %.2f %.2f", r.x / Route.IN, r.y / Route.IN,
                    Math.toDegrees(r.heading));
            telemetry.addData("Attempts / pulses", "%d / %d", mission.attempts, mission.pulses);
            if (spinning) shooter.show(telemetry);
        }
    }

    private void startShooter() {
        try {
            if (!intakeIO.channelReady()) {
                scoringFault = "Intake channel or overcurrent fault";
            } else {
                shooter.startLegacyAuto();
                scoringFault = shooter.gate.fault;
                if (scoringFault.isEmpty() && shooter.bothCommanded()) {
                    spinning = true;
                    mission.shooterStarted(System.nanoTime());
                    return;
                }
                if (scoringFault.isEmpty()) scoringFault = "Shooter unavailable";
            }
        } catch (RuntimeException e) {
            scoringFault = "Shooter start: " + e;
        }
        stopScoring();
        mission.skipScoring(scoringFault);
    }

    private String mechanismStatus() {
        return (shooter == null ? " shooter=unavailable" : " " + shooter.autoStatus())
                + " intake=" + (intake == null ? 0 : intake.getCommandedPower());
    }

    static boolean commandFeed(ShooterSubsystem shooter, IntakeSubsystem intake, boolean request) {
        // Mirror BaseTeleOp RT only after the regulated feeder interlock accepts.
        boolean feeding = shooter.feed(request && shooter.bothCommanded());
        intake.update(feeding ? 1.0 : 0.0, 0.0);
        return feeding == request;
    }

    private void stopScoring() {
        spinning = false;
        stopScoring(shooter, intake);
    }

    static void stopScoring(ShooterSubsystem shooter, IntakeSubsystem intake) {
        try { if (shooter != null) shooter.stop(); }
        finally { if (intake != null) intake.stop(); }
    }

    private void halt() {
        try { if (drive != null) drive.stop(); }
        finally { stopScoring(); }
    }

    private void finish(String fault) {
        halt();
        terminal = true;
        if (mission == null) {
            result = "AUTO LOCKED " + fault;
        } else {
            if (fault != null) mission.abort(fault);
            DryRoute r = mission.route;
            result = "AUTO " + mission.stage + " scoring=" + mission.scoring
                    + " attempts=" + mission.attempts + " pulses=" + mission.pulses
                    + " elapsedMs=" + mission.elapsed(System.nanoTime()) + " departureMs=" + mission.departureMs
                    + " estimateM=" + r.x + "," + r.y + "," + r.heading + " reason=" + mission.reason;
        }
        if (mission != null) result += " FL/FR/RL=" + java.util.Arrays.toString(lastTicks)
                + " frontCommonTicks=" + mission.route.frontCommonTicks
                + " peakCommonTicks=" + mission.route.peakCommonTicks;
        session.finish("END " + result + mechanismStatus());
        showResult();
    }

    private void showResult() {
        telemetry.clearAll();
        if (mission != null) telemetry.addData("END", "%s %s %s", mission.stage, mission.scoring, mission.reason);
        telemetry.addLine(result);
        telemetry.addData("Session", session.status);
        telemetry.addLine("Motors stopped. Press FTC STOP.");
        telemetry.update();
    }

    @Override public void stop() {
        terminal = true;
        try { halt(); }
        finally {
            if (mission != null && !mission.done()) {
                mission.abort("FTC STOP");
                result = "AUTO ABORT STOP attempts=" + mission.attempts;
            }
            if (session != null) session.finish("END " + result);
            try { if (snapshot != null) snapshot.close(); }
            finally { if (camera != null) camera.close(); }
        }
    }
}
