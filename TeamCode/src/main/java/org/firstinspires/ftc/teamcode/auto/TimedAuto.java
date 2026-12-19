package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.auto.TimedRoute.Phase.*;
import static org.firstinspires.ftc.teamcode.config.RobotConfig.Vision.MAX_TARGET_AGE_NANOS;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import org.firstinspires.ftc.teamcode.config.RobotConfig.Drive;
import org.firstinspires.ftc.teamcode.config.RobotConfig.Intake;
import org.firstinspires.ftc.teamcode.control.RevImuHeadingSource;
import org.firstinspires.ftc.teamcode.drive.DriveIO;
import org.firstinspires.ftc.teamcode.drive.RevMecanumDriveIO;
import org.firstinspires.ftc.teamcode.mechanisms.intake.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.mechanisms.intake.RevIntakeIO;
import org.firstinspires.ftc.teamcode.mechanisms.shooter.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.vision.TargetObservation;
import org.firstinspires.ftc.teamcode.vision.VisionPortalVisionIO;

@Autonomous(name = "ITOBOT: TIMED AUTO", group = "ITOBOT")
public final class TimedAuto extends OpMode {
    private RevMecanumDriveIO drive;
    // Read Hub alerts only. RevMecanumDriveIO remains the sole drive writer.
    private DcMotorEx[] driveChannels;
    private RevImuHeadingSource imu;
    private DriveSnapshot snapshot;
    private RevIntakeIO intakeIO;
    private IntakeSubsystem intake;
    private ShooterSubsystem shooter;
    private VisionPortalVisionIO camera;
    private AutoSession session;
    private TimedRoute route;
    private boolean terminal;
    private String unavailable = "";

    @Override public void init() {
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
        try {
            intakeIO = new RevIntakeIO(hardwareMap);
            intake = new IntakeSubsystem(intakeIO, Intake.INTAKE_POWER,
                    Intake.OUTTAKE_POWER, Intake.TRIGGER_DEADBAND);
            shooter = new ShooterSubsystem(hardwareMap, false);
            camera = new VisionPortalVisionIO(hardwareMap);
        } catch (RuntimeException e) {
            unavailable = "Scoring unavailable: " + e;
            stopScoring();
        }
        telemetry.addLine(unavailable.isEmpty() ? "RED / TIMED AUTO V2" : unavailable);
    }

    @Override public void start() {
        if (!terminal) route = new TimedRoute(System.nanoTime());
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
            shooter.update();
            if (!shooter.gate.fault.isEmpty() || !intakeIO.channelReady()) {
                finish("Scoring hardware fault " + shooter.gate.fault);
                return;
            }
        }
        TargetObservation raw = TargetObservation.NONE;
        if (before.tracking() && unavailable.isEmpty()) {
            try {
                raw = camera.getScorableTarget("RED", System.nanoTime());
            } catch (RuntimeException e) {
                unavailable = "Camera lost: " + e;
            }
        }
        long now = System.nanoTime();
        route.step(now, ticks, yaw, raw, before.spinning() && shooter.readyToFeed());
        if (route.done()) { finish(route.reason); return; }
        if (route.phase.tracking() && !unavailable.isEmpty()) route.depart(now, unavailable);

        if (late(cycle, now)) return;
        if (before.spinning() && !route.phase.spinning()) stopScoring();
        drive.setAutonomousWheelSpeeds(route.wheels);
        if (drive.forwardLimited() || drive.forwardUnobserved()) { finish("Drive inhibited"); return; }

        // Commit zero drive before starting either shooter. Recheck freshness
        // after the Hub writes, immediately before enabling any scoring output.
        if (route.phase.spinning()) {
            long commit = System.nanoTime();
            if (late(cycle, commit)) return;
            if (!raw.isFresh(commit, MAX_TARGET_AGE_NANOS) || route.elapsed(commit) >= TimedRoute.CUTOFF_MS) {
                stopScoring();
                route.depart(commit, "Stale target or park reserve");
            } else if (!intakeIO.channelReady()) {
                finish("Intake channel fault");
                return;
            } else if (!applyScoring(before, route.phase, shooter, intake)) {
                if (!shooter.gate.fault.isEmpty()) { finish(shooter.gate.fault); return; }
                stopScoring();
                route.depart(commit, "Scoring interlock");
            }
        }
        session.sample(route.phase.name(), now, ticks, yaw, imu.yawRateRadiansPerSecond(),
                route.wheels, route.wheels, "elapsedMs=" + route.elapsed(now) + " headingDeg=" + route.heading
                + " bearing=" + route.target.bearingRadians + " ageNs=" + (now - route.target.timestampNanos)
                + " target=" + route.target.identity + " reason=" + route.reason
                + (shooter == null ? "" : " " + shooter.autoStatus())
                + " intake=" + (intake == null ? 0 : intake.getCommandedPower()));
        telemetry.addData("TIMED AUTO", "%s / %d ms / %.1f deg", route.phase, route.elapsed(now), route.heading);
        telemetry.addData("Scoring", route.reason);
    }

    private boolean late(long cycle, long now) {
        if (!gamepad1.b && now - cycle < 100_000_000L && route.elapsed(now) < TimedRoute.DEADLINE_MS)
            return false;
        finish("Late command or operator abort");
        return true;
    }

    static boolean applyScoring(TimedRoute.Phase before, TimedRoute.Phase phase,
                                ShooterSubsystem shooter, IntakeSubsystem intake) {
        if (before == AIM && phase == SPINUP) shooter.startLegacyAuto();
        boolean request = phase == FEED;
        boolean feeding = shooter.feed(request && shooter.bothCommanded());
        intake.update(feeding ? 1 : 0, 0);
        return shooter.bothCommanded() && feeding == request && shooter.gate.fault.isEmpty();
    }

    private void stopScoring() { stopAll(null, shooter, intake); }

    static void stopAll(DriveIO drive, ShooterSubsystem shooter, IntakeSubsystem intake) {
        try { if (drive != null) drive.stop(); }
        finally {
            try { if (shooter != null) shooter.stop(); }
            finally { if (intake != null) intake.stop(); }
        }
    }

    private void finish(String reason) {
        terminal = true;
        if (route != null && !route.done()) route.abort(reason);
        stopAll(drive, shooter, intake);
        String result = "TIMED " + (route == null ? ABORT : route.phase)
                + " elapsedMs=" + (route == null ? 0 : route.elapsed(System.nanoTime())) + " reason=" + reason;
        if (session != null) session.finish("END " + result);
        telemetry.addLine(result);
    }

    @Override public void stop() {
        try { finish("FTC STOP"); }
        finally {
            try { if (snapshot != null) snapshot.close(); }
            finally { if (camera != null) camera.close(); }
        }
    }
}
