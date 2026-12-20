package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.auto.TimedRoute.Phase.*;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import java.util.function.LongSupplier;
import java.util.function.Consumer;
import org.firstinspires.ftc.teamcode.drive.WheelSpeeds;
import org.firstinspires.ftc.teamcode.BuildConfig;
import org.firstinspires.ftc.teamcode.auto.TimedRoute.Phase;
import org.firstinspires.ftc.teamcode.config.RobotConfig.Drive;
import org.firstinspires.ftc.teamcode.config.RobotConfig.Intake;
import org.firstinspires.ftc.teamcode.config.RobotConfig.Shooter;
import org.firstinspires.ftc.teamcode.control.RevImuHeadingSource;
import org.firstinspires.ftc.teamcode.drive.DriveIO;
import org.firstinspires.ftc.teamcode.drive.RevMecanumDriveIO;
import org.firstinspires.ftc.teamcode.mechanisms.intake.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.mechanisms.intake.RevIntakeIO;
import org.firstinspires.ftc.teamcode.mechanisms.shooter.ShooterSubsystem;

@Autonomous(name = "ITOBOT: RED DIRECT SHOOT", group = "Field Test")
public class RedDirectShoot extends OpMode {
    private final CompetitionVariant variant;
    private final String label;
    private final boolean competition;

    public RedDirectShoot() {
        variant = CompetitionVariant.RED_NORMAL;
        label = "ITOBOT: RED DIRECT SHOOT";
        competition = false;
    }

    private RedDirectShoot(CompetitionVariant variant) {
        this.variant = variant;
        label = variant.label;
        competition = true;
    }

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
    private DcMotorEx[] inactive;
    private boolean waitLogged;

    @Override public void init() {
        MirrorPlan plan = competition && variant.path.mirror ? new MirrorPlan(variant.field.flipX) : null;
        telemetry.addLine(label + " / NO VISION");
        telemetry.addLine(variant.directScoring() ? "FIRES AT START / rear aimed at " + variant.target
                : variant.path.mirror ? "PARK ONLY / 8 s STATIONARY AFTER START" : "PARK ONLY");
        telemetry.addData("Front against wall", "%s / %.0f deg", variant.side,
                plan == null ? (variant.field.heading(270) + 360) % 360 : plan.initial);
        telemetry.addData("Pivot (in)", "(%.3f, %.4f) / reverse to P1", plan == null ? variant.path.startX : plan.x[0], plan == null ? variant.path.startY : plan.y[0]);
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
            if (competition && variant.path.mirror) {
                drive.stop();
                // Clear any configured scoring outputs without requiring scoring hardware.
                inactive = new DcMotorEx[]{hardwareMap.tryGet(DcMotorEx.class, Shooter.LEFT_NAME),
                        hardwareMap.tryGet(DcMotorEx.class, Shooter.RIGHT_NAME),
                        hardwareMap.tryGet(DcMotorEx.class, Shooter.FEEDER_NAME),
                        hardwareMap.tryGet(DcMotorEx.class, Intake.NAME)};
                Run.zero(inactive);
            }
            if (!variant.directScoring()) return;
            intakeIO = new RevIntakeIO(hardwareMap);
            intake = new IntakeSubsystem(intakeIO, Intake.INTAKE_POWER,
                    Intake.OUTTAKE_POWER, Intake.TRIGGER_DEADBAND);
            shooter = new ShooterSubsystem(hardwareMap, false);
        } catch (RuntimeException e) {
            finish("Init fault: " + e);
        }
    }

    final Run createRun(DriveIO io, LongSupplier clock) {
        return competition ? new Run(variant, io, shooter, intake, clock)
                : new Run(io, shooter, intake, clock);
    }

    @Override public void start() {
        if (terminal) return;
        run = createRun(drive, System::nanoTime);
        if (run.route.waiting()) {
            session.offer("MIRROR START ns=" + run.route.start + " opMode=" + label
                    + " source=" + BuildConfig.SOURCE_REVISION);
        }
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
                if (route.path.plan != null) {
                    if (!route.waiting() && !waitLogged) {
                        session.offer("MIRROR WAIT COMPLETE ns=" + route.delayCompleted
                                + " elapsedMs=" + route.elapsed(route.delayCompleted));
                        waitLogged = true;
                    }
                    if (gamepad1.b) { finish("Operator abort"); return; }
                    boolean first = run.writeMirror(drive::setAutonomousWheelSpeeds, inactive);
                    if (route.done()) { finish(route.reason); return; }
                    if (first) session.offer("MIRROR FIRST NONZERO ns=" + run.firstCommand
                            + " elapsedMs=" + route.elapsed(run.firstCommand)
                            + " left=" + route.wheels.frontLeft + " right=" + route.wheels.frontRight);
                } else drive.setAutonomousWheelSpeeds(route.wheels);
                if (drive.forwardLimited() || drive.forwardUnobserved()) { finish("Drive inhibited"); return; }
            }
            String state = route.state();
            if (route.waiting()) {
                telemetry.addData("MIRROR WAIT", "%.2f s", (VariantRoute.MIRROR_DELAY_MS-route.elapsed(cycle)) / 1000.0);
                telemetry.addData("Source", BuildConfig.SOURCE_REVISION);
            }
            session.sample(state, cycle, ticks, yaw, imu.yawRateRadiansPerSecond(),
                    route.wheels, route.wheels, "heading=" + route.heading + (shooter == null ? " park only"
                    : " " + shooter.autoStatus() + " intake=" + intake.getCommandedPower()));
            telemetry.addData(label, "%s / %d ms / %.1f deg", state, route.elapsed(cycle), route.heading);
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
        long firstCommand;

        static void zero(DcMotorEx[] motors) {
            for (DcMotorEx m : motors) if (m != null) m.setPower(0);
        }

        // Final interlock at the autonomous drive write, independent of phase timing.
        boolean writeMirror(Consumer<WheelSpeeds> output, DcMotorEx[] inactive) {
            long now = clock.getAsLong();
            if (now < route.start || route.elapsed(now) >= TimedRoute.DEADLINE_MS) route.abort("Deadline");
            if (route.done() || route.waiting() || route.elapsed(now) < VariantRoute.MIRROR_DELAY_MS) {
                output.accept(WheelSpeeds.STOP);
                zero(inactive);
                return false;
            }
            WheelSpeeds w = route.wheels;
            output.accept(w);
            if (firstCommand != 0 || w.frontLeft == 0 && w.frontRight == 0) return false;
            firstCommand = now;
            return true;
        }

        Run(DriveIO drive, ShooterSubsystem shooter, IntakeSubsystem intake, LongSupplier clock) {
            this(null, drive, shooter, intake, clock);
        }

        Run(CompetitionVariant variant, DriveIO drive, ShooterSubsystem shooter,
                IntakeSubsystem intake, LongSupplier clock) {
            this.drive = drive;
            this.shooter = shooter;
            this.intake = intake;
            this.clock = clock;
            // The original no-selection constructor is the frozen RED DIRECT SHOOT.
            route = variant == null ? VariantRoute.fallback(clock.getAsLong())
                    : VariantRoute.direct(variant, clock.getAsLong());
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
            route.stepDirect(now, ticks, yaw);
            if (route.done()) return;
            if (!started && route.phase == SPINUP) {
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

    @Autonomous(name = "ITOBOT: RED NORMAL", group = "Competition")
    public static final class RedNormal extends RedDirectShoot {
        public RedNormal() { super(CompetitionVariant.RED_NORMAL); }
    }

    @Autonomous(name = "ITOBOT: RED MIRROR", group = "Competition")
    public static final class RedMirror extends RedDirectShoot {
        public RedMirror() { super(CompetitionVariant.RED_MIRROR); }
    }

    @Autonomous(name = "ITOBOT: BLUE NORMAL", group = "Competition")
    public static final class BlueNormal extends RedDirectShoot {
        public BlueNormal() { super(CompetitionVariant.BLUE_NORMAL); }
    }

    @Autonomous(name = "ITOBOT: BLUE MIRROR", group = "Competition")
    public static final class BlueMirror extends RedDirectShoot {
        public BlueMirror() { super(CompetitionVariant.BLUE_MIRROR); }
    }

    @Autonomous(name = "ITOBOT: RED PARK", group = "Competition")
    public static final class RedPark extends RedDirectShoot {
        public RedPark() { super(CompetitionVariant.RED_PARK); }
    }

    @Autonomous(name = "ITOBOT: RED PARK MIRROR", group = "Competition")
    public static final class RedParkMirror extends RedDirectShoot {
        public RedParkMirror() { super(CompetitionVariant.RED_PARK_MIRROR); }
    }

    @Autonomous(name = "ITOBOT: BLUE PARK", group = "Competition")
    public static final class BluePark extends RedDirectShoot {
        public BluePark() { super(CompetitionVariant.BLUE_PARK); }
    }

    @Autonomous(name = "ITOBOT: BLUE PARK MIRROR", group = "Competition")
    public static final class BlueParkMirror extends RedDirectShoot {
        public BlueParkMirror() { super(CompetitionVariant.BLUE_PARK_MIRROR); }
    }
}
