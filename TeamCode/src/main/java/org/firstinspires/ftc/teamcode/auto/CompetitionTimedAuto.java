package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.auto.TimedRoute.Phase.*;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.teamcode.BuildConfig;
import org.firstinspires.ftc.teamcode.config.RobotConfig.Drive;
import org.firstinspires.ftc.teamcode.config.RobotConfig.Intake;
import org.firstinspires.ftc.teamcode.control.RevImuHeadingSource;
import org.firstinspires.ftc.teamcode.drive.RevMecanumDriveIO;
import org.firstinspires.ftc.teamcode.mechanisms.intake.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.mechanisms.intake.RevIntakeIO;
import org.firstinspires.ftc.teamcode.mechanisms.shooter.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.vision.TargetObservation;
import org.firstinspires.ftc.teamcode.vision.VisionPortalVisionIO;

/** One lifecycle for all eight Driver Station entries. */
public abstract class CompetitionTimedAuto extends OpMode {
    private final CompetitionVariant variant;

    private final String legacyLabel;

    CompetitionTimedAuto(CompetitionVariant variant) {
        this.variant = variant;
        legacyLabel = "ITOBOT: LEGACY " + variant.name().replace('_', ' ');
    }

    private RevMecanumDriveIO drive;
    // Read Hub alerts only. RevMecanumDriveIO remains the sole drive writer.
    private DcMotorEx[] driveChannels;
    private RevImuHeadingSource imu;
    private DriveSnapshot snapshot;
    private final Scoring scoring = new Scoring();
    private AutoSession session;
    private VariantRoute route;
    private boolean terminal;

    @Override public void init() {
        telemetry.addLine(legacyLabel);
        telemetry.addData("Alliance", variant.alliance);
        FieldRoute field = variant.field;
        telemetry.addData("Start", "%s (%.3f, %.4f) %.0f deg", variant.side,
                variant.path.startX, variant.path.startY, field.heading(90));
        telemetry.addData("Transform", field);
        telemetry.addData("Target", variant.target);
        telemetry.addData("Mode", !variant.scoring ? "PARK ONLY"
                : variant.path.mirror ? "CONDITIONAL SCORING / PARK" : "SCORING");
        telemetry.addData("Source", BuildConfig.SOURCE_REVISION);
        if (!variant.enabled()) {
            finish("BLOCKED - " + variant.blockReason());
            return;
        }
        telemetry.addLine("FIELD TEST - physical acceptance pending");
        if (variant.path.mirror)
            telemetry.addLine("Check rear camera, start FLOWER and wall clearance");
        session = AutoSession.open(this);
        try {
            drive = new RevMecanumDriveIO(hardwareMap);
            driveChannels = new DcMotorEx[]{
                hardwareMap.get(DcMotorEx.class, Drive.FRONT_LEFT_NAME),
                hardwareMap.get(DcMotorEx.class, Drive.FRONT_RIGHT_NAME),
                hardwareMap.get(DcMotorEx.class, Drive.REAR_LEFT_NAME),
                hardwareMap.get(DcMotorEx.class, Drive.REAR_RIGHT_NAME)
            };
            imu = new RevImuHeadingSource(hardwareMap);
            snapshot = new DriveSnapshot(hardwareMap, 3);
        } catch (RuntimeException e) {
            finish("Drive init: " + e);
            return;
        }
        scoring.init(variant, hardwareMap);
        if (!scoring.unavailable.isEmpty()) telemetry.addLine(scoring.unavailable);
    }

    @Override public void start() {
        if (!terminal) route = new VariantRoute(variant, System.nanoTime());
    }

    @Override public void loop() {
        if (terminal) return;
        try {
            cycle();
        } catch (RuntimeException e) {
            finish("Hardware I/O: " + e);
        }
    }

    private void cycle() {
        long cycle = System.nanoTime();
        if (gamepad1.b || session.failure != null || route.elapsed(cycle) >= TimedRoute.DEADLINE_MS) {
            finish(gamepad1.b ? "Operator abort" : session.failure != null ? session.failure : "Deadline");
            return;
        }
        int[] ticks = snapshot.read(drive);
        double yaw = imu.checkedHeadingRadians(System.nanoTime());
        if (!drive.autonomousChannelsReady()) { finish("Drive channel fault"); return; }
        for (DcMotorEx motor : driveChannels) {
            if (motor.isOverCurrent()) { finish("Drive overcurrent"); return; }
        }
        TimedRoute.Phase before = route.phase;
        if (before.spinning()) {
            scoring.shooter.update();
            if (!scoring.shooter.gate.fault.isEmpty() || !scoring.intakeIO.channelReady()) {
                finish("Scoring hardware fault " + scoring.shooter.gate.fault);
                return;
            }
        }
        TargetObservation raw = TargetObservation.NONE;
        if (before == AIM && scoring.unavailable.isEmpty()) {
            try {
                raw = scoring.camera.getScorableTarget(variant.alliance, System.nanoTime());
            } catch (RuntimeException e) {
                scoring.unavailable = "Camera lost: " + e;
            }
        }
        long now = System.nanoTime();
        route.step(now, ticks, yaw, raw);
        if (route.done()) { finish(route.reason); return; }
        if (route.phase == AIM && !scoring.unavailable.isEmpty()) route.depart(now, scoring.unavailable);

        if (late(cycle, now)) return;
        if (before.spinning() && !route.phase.spinning()) stopScoring();
        drive.setAutonomousWheelSpeeds(route.wheels);
        if (drive.forwardLimited() || drive.forwardUnobserved()) { finish("Drive inhibited"); return; }

        // Drive STOP has been committed. Only phase edges change scoring outputs.
        if (route.phase.spinning()) {
            long commit = System.nanoTime();
            if (late(cycle, commit)) return;
            if (route.elapsed(commit) >= TimedRoute.CUTOFF_MS) {
                stopScoring();
                route.depart(commit, "Park reserve");
            } else if (before != route.phase) {
                if (!scoring.intakeIO.channelReady()) { finish("Intake channel fault"); return; }
                if (variant.path.mirror && before == AIM) {
                    commit = System.nanoTime();
                    if (late(cycle, commit) || !route.confirmMirrorStart(commit)) return;
                }
                if (TimedAuto.applyScoring(before, route.phase, scoring.shooter, scoring.intake)) {
                    route.scoringOutputStarted(System.nanoTime());
                } else {
                    if (!scoring.shooter.gate.fault.isEmpty()) { finish(scoring.shooter.gate.fault); return; }
                    stopScoring();
                    route.depart(commit, "Scoring interlock");
                }
            }
        }
        session.sample(route.phase.name(), now, ticks, yaw, imu.yawRateRadiansPerSecond(),
                route.wheels, route.wheels, "elapsedMs=" + route.elapsed(now) + " headingDeg=" + route.heading
                + " bearing=" + route.target.bearingRadians + " ageNs=" + (now - route.target.timestampNanos)
                + " target=" + route.target.identity + " reason=" + route.reason
                + (scoring.shooter == null ? "" : " " + scoring.shooter.autoStatus())
                + " intake=" + (scoring.intake == null ? 0 : scoring.intake.getCommandedPower()));
        telemetry.addData(legacyLabel, "%s / %d ms / %.1f deg", route.phase, route.elapsed(now), route.heading);
        telemetry.addData("Scoring", route.reason);
    }

    private boolean late(long cycle, long now) {
        if (!gamepad1.b && now - cycle < 100_000_000L && route.elapsed(now) < TimedRoute.DEADLINE_MS)
            return false;
        finish("Late command or operator abort");
        return true;
    }

    static final class Scoring {
        RevIntakeIO intakeIO;
        IntakeSubsystem intake;
        ShooterSubsystem shooter;
        VisionPortalVisionIO camera;
        String unavailable = "";

        void init(CompetitionVariant variant, HardwareMap hardwareMap) {
            if (!variant.scoring || !variant.enabled()) return;
            try {
                intakeIO = new RevIntakeIO(hardwareMap);
                intake = new IntakeSubsystem(intakeIO, Intake.INTAKE_POWER,
                        Intake.OUTTAKE_POWER, Intake.TRIGGER_DEADBAND);
                shooter = new ShooterSubsystem(hardwareMap, false);
                camera = new VisionPortalVisionIO(hardwareMap);
            } catch (RuntimeException e) {
                unavailable = "Scoring unavailable: " + e;
                TimedAuto.stopAll(null, shooter, intake);
            }
        }
    }

    private void stopScoring() { TimedAuto.stopAll(null, scoring.shooter, scoring.intake); }

    private void finish(String reason) {
        terminal = true;
        if (route != null && !route.done()) route.abort(reason);
        TimedAuto.stopAll(drive, scoring.shooter, scoring.intake);
        String result = legacyLabel + " " + (route == null ? ABORT : route.phase)
                + " elapsedMs=" + (route == null ? 0 : route.elapsed(System.nanoTime())) + " reason=" + reason;
        if (session != null) session.finish("END " + result);
        telemetry.addLine(result);
    }

    @Override public void stop() {
        try { finish("FTC STOP"); }
        finally {
            try { if (snapshot != null) snapshot.close(); }
            finally { if (scoring.camera != null) scoring.camera.close(); }
        }
    }

    @Autonomous(name = "ITOBOT: LEGACY RED NORMAL", group = "Legacy Vision")
    public static final class RedNormal extends CompetitionTimedAuto {
        public RedNormal() { super(CompetitionVariant.RED_NORMAL); }
    }

    @Autonomous(name = "ITOBOT: LEGACY RED MIRROR", group = "Legacy Vision")
    public static final class RedMirror extends CompetitionTimedAuto {
        public RedMirror() { super(CompetitionVariant.RED_MIRROR); }
    }

    @Autonomous(name = "ITOBOT: LEGACY BLUE NORMAL", group = "Legacy Vision")
    public static final class BlueNormal extends CompetitionTimedAuto {
        public BlueNormal() { super(CompetitionVariant.BLUE_NORMAL); }
    }

    @Autonomous(name = "ITOBOT: LEGACY BLUE MIRROR", group = "Legacy Vision")
    public static final class BlueMirror extends CompetitionTimedAuto {
        public BlueMirror() { super(CompetitionVariant.BLUE_MIRROR); }
    }

    @Autonomous(name = "ITOBOT: LEGACY RED PARK", group = "Legacy Vision")
    public static final class RedPark extends CompetitionTimedAuto {
        public RedPark() { super(CompetitionVariant.RED_PARK); }
    }

    @Autonomous(name = "ITOBOT: LEGACY RED PARK MIRROR", group = "Legacy Vision")
    public static final class RedParkMirror extends CompetitionTimedAuto {
        public RedParkMirror() { super(CompetitionVariant.RED_PARK_MIRROR); }
    }

    @Autonomous(name = "ITOBOT: LEGACY BLUE PARK", group = "Legacy Vision")
    public static final class BluePark extends CompetitionTimedAuto {
        public BluePark() { super(CompetitionVariant.BLUE_PARK); }
    }

    @Autonomous(name = "ITOBOT: LEGACY BLUE PARK MIRROR", group = "Legacy Vision")
    public static final class BlueParkMirror extends CompetitionTimedAuto {
        public BlueParkMirror() { super(CompetitionVariant.BLUE_PARK_MIRROR); }
    }
}
