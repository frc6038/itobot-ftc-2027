package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.auto.TimedRoute.Phase.*;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import java.util.function.LongSupplier;
import org.firstinspires.ftc.teamcode.BuildConfig;
import org.firstinspires.ftc.teamcode.auto.TimedRoute.Phase;
import org.firstinspires.ftc.teamcode.config.RobotConfig.Drive;
import org.firstinspires.ftc.teamcode.config.RobotConfig.Intake;
import org.firstinspires.ftc.teamcode.control.RevImuHeadingSource;
import org.firstinspires.ftc.teamcode.drive.DriveIO;
import org.firstinspires.ftc.teamcode.drive.RevMecanumDriveIO;
import org.firstinspires.ftc.teamcode.mechanisms.intake.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.mechanisms.intake.RevIntakeIO;
import org.firstinspires.ftc.teamcode.mechanisms.shooter.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.vision.TargetObservation;

@Autonomous(name = "ITOBOT: RED DIRECT SHOOT", group = "Field Test")
public final class RedDirectShoot extends OpMode {
    private RevMecanumDriveIO drive;
    private DcMotorEx[] motors;
    private DriveSnapshot snapshot;
    private RevImuHeadingSource imu;
    private RevIntakeIO intakeIO;
    private IntakeSubsystem intake;
    private ShooterSubsystem shooter;
    private AutoSession session;
    private Run run;
    private boolean terminal;

    @Override public void init() {
        telemetry.addLine("RED DIRECT SHOOT / FIRES AT START / NO VISION");
        telemetry.addLine("Front against audience wall, 270 deg. Rear aimed at RED AUDIENCE.");
        telemetry.addLine("Pivot (58.924, 7.7911) in / reverse to P1 / FIELD TEST");
        telemetry.addData("Source", BuildConfig.SOURCE_REVISION);
        try {
            session = AutoSession.open(this);
            drive = new RevMecanumDriveIO(hardwareMap);
            motors = new DcMotorEx[]{
                hardwareMap.get(DcMotorEx.class, Drive.FRONT_LEFT_NAME),
                hardwareMap.get(DcMotorEx.class, Drive.FRONT_RIGHT_NAME),
                hardwareMap.get(DcMotorEx.class, Drive.REAR_LEFT_NAME),
                hardwareMap.get(DcMotorEx.class, Drive.REAR_RIGHT_NAME)
            };
            imu = new RevImuHeadingSource(hardwareMap);
            snapshot = new DriveSnapshot(hardwareMap, 3);
            intakeIO = new RevIntakeIO(hardwareMap);
            intake = new IntakeSubsystem(intakeIO, Intake.INTAKE_POWER,
                    Intake.OUTTAKE_POWER, Intake.TRIGGER_DEADBAND);
            shooter = new ShooterSubsystem(hardwareMap, false);
        } catch (RuntimeException e) {
            finish("Init fault: " + e);
        }
    }

    @Override public void start() {
        if (terminal) return;
        run = new Run(drive, shooter, intake, System::nanoTime);
        loop(); // Commit the first shot command in START itself.
    }

    @Override public void loop() {
        if (terminal) return;
        try {
            long cycle = System.nanoTime();
            VariantRoute route = run.route;
            if (gamepad1.b || session.failure != null || route.elapsed(cycle) >= TimedRoute.DEADLINE_MS) {
                finish(gamepad1.b ? "Operator abort" : session.failure != null ? session.failure : "Deadline");
                return;
            }
            int[] ticks = snapshot.read(drive);
            double yaw = imu.checkedHeadingRadians(System.nanoTime());
            if (!drive.autonomousChannelsReady()) { finish("Drive fault"); return; }
            for (DcMotorEx motor : motors) {
                if (motor.isOverCurrent()) { finish("Drive overcurrent"); return; }
            }
            boolean intakeReady = !route.phase.spinning() || intakeIO.channelReady();
            if (gamepad1.b) { finish("Operator abort"); return; }
            run.step(cycle, ticks, yaw, intakeReady);
            if (route.done()) { finish(route.reason); return; }
            if (!route.phase.spinning()) {
                drive.setAutonomousWheelSpeeds(route.wheels);
                if (drive.forwardLimited() || drive.forwardUnobserved()) { finish("Drive inhibited"); return; }
            }
            session.sample(route.phase.name(), cycle, ticks, yaw, imu.yawRateRadiansPerSecond(),
                    route.wheels, route.wheels, "heading=" + route.heading + " " + shooter.autoStatus()
                    + " intake=" + intake.getCommandedPower());
            telemetry.addData("RED DIRECT", "%s / %d ms / %.1f deg", route.phase, route.elapsed(cycle), route.heading);
        } catch (RuntimeException e) {
            finish("Hardware I/O: " + e);
        }
    }

    private void finish(String why) {
        terminal = true;
        try {
            if (run != null) run.stop(why);
            else TimedAuto.stopAll(drive, shooter, intake);
        } finally {
            String result = (run == null ? ABORT : run.route.phase) + " " + why;
            if (session != null) session.finish("END " + result);
            telemetry.addLine(result);
        }
    }

    @Override public void stop() {
        try { finish("FTC STOP"); }
        finally { if (snapshot != null) snapshot.close(); }
    }

    static final class Run {
        final VariantRoute route;
        private final DriveIO drive;
        private final ShooterSubsystem shooter;
        private final IntakeSubsystem intake;
        private final LongSupplier clock;
        private boolean started;

        Run(DriveIO drive, ShooterSubsystem shooter, IntakeSubsystem intake, LongSupplier clock) {
            this.drive = drive;
            this.shooter = shooter;
            this.intake = intake;
            this.clock = clock;
            route = VariantRoute.redDirect(clock.getAsLong());
        }

        void stop(String why) {
            if (!route.done()) route.abort(why);
            TimedAuto.stopAll(drive, shooter, intake);
        }

        void step(long cycle, int[] ticks, double yaw, boolean intakeReady) {
            if (route.done()) return;
            Phase before = route.phase;
            if (before.spinning()) {
                drive.stop();
                if (started) shooter.update();
                if (!intakeReady || !shooter.gate.fault.isEmpty()) {
                    route.abort("Scoring channel fault " + shooter.gate.fault);
                    return;
                }
            }
            long now = clock.getAsLong();
            if (now - cycle >= 100_000_000L) { route.abort("Late command"); return; }
            route.step(now, ticks, yaw, TargetObservation.NONE);
            if (route.done()) return;
            if (!started) {
                shooter.startRedDirectShoot();
                if (!shooter.bothCommanded() || !shooter.gate.fault.isEmpty()) {
                    route.abort("Shooter start failed " + shooter.gate.fault);
                    return;
                }
                started = true;
                route.scoringOutputStarted(clock.getAsLong());
            } else if (before == SPINUP && route.phase == FEED) {
                if (!TimedAuto.applyScoring(before, FEED, shooter, intake)) {
                    route.abort("Feed interlock");
                    return;
                }
                route.scoringOutputStarted(clock.getAsLong());
            } else if (before == FEED && route.phase == DRIVE_P1) {
                TimedAuto.stopAll(null, shooter, intake);
            }
        }
    }
}
