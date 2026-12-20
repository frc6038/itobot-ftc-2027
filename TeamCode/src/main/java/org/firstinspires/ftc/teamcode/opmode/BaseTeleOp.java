package org.firstinspires.ftc.teamcode.opmode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.auto.ShotLock;
import org.firstinspires.ftc.teamcode.mechanisms.shooter.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.mechanisms.intake.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.mechanisms.intake.RevIntakeIO;
import org.firstinspires.ftc.teamcode.mechanisms.lift.DualServoLift;
import org.firstinspires.ftc.teamcode.control.HeadingController;
import org.firstinspires.ftc.teamcode.control.HorizontalAimController;
import org.firstinspires.ftc.teamcode.control.RevImuHeadingSource;
import org.firstinspires.ftc.teamcode.drive.DriveInputProcessor;
import org.firstinspires.ftc.teamcode.drive.DriveSubsystem;
import org.firstinspires.ftc.teamcode.drive.MecanumDrive;
import org.firstinspires.ftc.teamcode.drive.RevMecanumDriveIO;
import org.firstinspires.ftc.teamcode.vision.TargetObservation;
import org.firstinspires.ftc.teamcode.vision.VisionPortalVisionIO;

/** Shared TeleOp controls; the selected profile governs shooter and feeder availability. */
abstract class BaseTeleOp extends OpMode {
    private final TeleOpProfile profile;
    private long lastShooterLogNs;
    private boolean lastFeedRequested;
    private boolean lastFeeding;
    private boolean lastShooterReady;

    private DriveSubsystem drive;
    private RevMecanumDriveIO wheels;
    private RevImuHeadingSource heading;
    private ShotLock shotLock;
    private IntakeSubsystem intake;
    private RevIntakeIO intakeIO;
    private boolean intakeFault;
    private DualServoLift lift;
    private String liftStatus;
    private boolean liftInitFault;
    private ShooterSubsystem shooter;
    private VisionPortalVisionIO vision;
    private HorizontalAimController horizontalAim;
    private String alliance = "NOT SELECTED";
    private String cameraStatus = "Unavailable";

    BaseTeleOp(TeleOpProfile profile) {
        this.profile = profile;
    }

    @Override
    public void init() {
        intake = null;
        intakeFault = false;
        shooter = new ShooterSubsystem(hardwareMap, !profile.shooterEnabled());
        lift = null;
        liftInitFault = false;
        liftStatus = "Disabled by configuration";
        if (profile.liftEnabled(RobotConfig.Lift.COMPETITION_ENABLED,
                RobotConfig.Lift.DISCONNECTED_BENCH_TEST, RobotConfig.Lift.ASSEMBLED_TRAVEL_VERIFIED)) {
            try {
                lift = new DualServoLift(hardwareMap);
                lift.confirmHardware();
                lift.checkPwm();
                liftStatus = RobotConfig.Lift.DISCONNECTED_BENCH_TEST
                        ? "DISCONNECTED LINKAGES ONLY" : "Assembled travel verified";
            } catch (RuntimeException error) {
                lift = null;
                liftInitFault = true;
                liftStatus = "Init fault: " + error;
            }
        }
        heading = new RevImuHeadingSource(hardwareMap);
        wheels = new RevMecanumDriveIO(hardwareMap);
        drive = new DriveSubsystem(new MecanumDrive(wheels), heading,
                new DriveInputProcessor(RobotConfig.Drive.INPUT_DEADBAND, RobotConfig.Drive.CUBIC_WEIGHT),
                new HeadingController(RobotConfig.Heading.KP, RobotConfig.Heading.MAX_CORRECTION),
                RobotConfig.Drive.MANUAL_ROTATION_THRESHOLD);
        if (RobotConfig.Intake.ENABLED) {
            try {
                intakeIO = new RevIntakeIO(hardwareMap);
                intake = new IntakeSubsystem(intakeIO,
                        RobotConfig.Intake.INTAKE_POWER, RobotConfig.Intake.OUTTAKE_POWER,
                        RobotConfig.Intake.TRIGGER_DEADBAND);
            } catch (RuntimeException error) {
                if (profile != TeleOpProfile.TEST) throw error;
                telemetry.addData("Intake unavailable", error.getMessage());
            }
        }
        horizontalAim = new HorizontalAimController(RobotConfig.Vision.AIM_KP,
                RobotConfig.Vision.AIM_MIN_TURN, RobotConfig.Vision.AIM_MAX_TURN,
                RobotConfig.Vision.AIM_TOLERANCE_RADIANS,
                RobotConfig.Vision.AIM_BEARING_OFFSET_RADIANS, RobotConfig.Vision.MAX_TARGET_AGE_NANOS);
        try {
            vision = new VisionPortalVisionIO(hardwareMap);
            cameraStatus = "Configured (waiting for frames)";
        } catch (RuntimeException error) {
            cameraStatus = "Unavailable: " + error.getMessage();
        }
        telemetry.addData("Intake", intake != null ? "Ready" : "Unavailable");
        telemetry.addLine("Drive: robot-centric; A zeroes heading; RB precision; B heading hold");
        telemetry.addLine("Before START: D-pad left RED / right BLUE. Hold LB to aim horizontally.");
        telemetry.addData("Camera", cameraStatus);
        showProfileTelemetry();
    }

    @Override
    public void init_loop() {
        if (gamepad1.dpad_left) alliance = "RED";
        else if (gamepad1.dpad_right) alliance = "BLUE";
        telemetry.addData("Alliance", alliance);
        telemetry.addData("Camera", cameraStatus);
        showProfileTelemetry();
        telemetry.update();
    }

    @Override
    public void start() {
        if (lift != null) lift.startDirect(gamepad1.x, gamepad1.y);
        if (profile.shooterEnabled()) {
            if (profile == TeleOpProfile.COMPETITION && RobotConfig.Vision.TELEOP_FEED_VERIFIED) {
                shotLock = new ShotLock(alliance, RobotConfig.Vision.AIM_BEARING_OFFSET_RADIANS,
                        RobotConfig.Vision.MIN_RANGE_METERS, RobotConfig.Vision.MAX_RANGE_METERS);
            }
            shooter.startLegacyTeleOp();
        }
    }

    @Override
    public void loop() {
        try {
            activeLoop();
        } catch (RuntimeException error) {
            stop();
            throw error;
        }
    }

    private void activeLoop() {
        shooter.update();
        if (profile.shooterEnabled() && intake != null && !intakeFault && !intakeIO.channelReady()) {
            intakeFault = true;
            shooter.stop();
            intake.stop();
        }
        if (intakeFault) telemetry.addLine("Intake channel or overcurrent fault - scoring stopped");
        if (lift != null) lift.updateDirect(gamepad1.x, gamepad1.y);
        if (gamepad1.a) drive.zeroHeading();
        // A stick override suspends aiming but must never turn LB + RT into manual feed.
        double lt = gamepad1.left_trigger, rt = gamepad1.right_trigger;
        boolean assisted = gamepad1.left_bumper;
        long now = System.nanoTime();
        TargetObservation target = !assisted || vision == null ? TargetObservation.NONE
                : vision.getScorableTarget(alliance, now);
        boolean aiming = assisted
                && Math.abs(gamepad1.right_stick_x) <= RobotConfig.Drive.INPUT_DEADBAND;
        double aimTurn = horizontalAim.calculate(target, now);
        drive.drive(gamepad1.left_stick_x, -gamepad1.left_stick_y, gamepad1.right_stick_x,
                false, gamepad1.right_bumper, RobotConfig.Drive.PRECISION_SCALE,
                gamepad1.b && !assisted,
                aiming, aimTurn);
        boolean intakeOnly = lt > RobotConfig.Intake.TRIGGER_DEADBAND
                && rt <= RobotConfig.Intake.TRIGGER_DEADBAND;
        boolean intakeAndFeed = rtOnly(lt, rt);
        boolean hardwareOk = intake != null && !intakeFault && !liftInitFault && (lift == null || lift.fault().isEmpty());
        boolean request = profile.feederPower(hardwareOk && intakeAndFeed) > 0;
        boolean still = request && aiming && shotLock != null && shooter.readyToFeed()
                && drive.stationaryCommand() && !gamepad1.a && wheels.wheelsStopped()
                && heading.settledForShot();
        boolean feeding;
        if (profile == TeleOpProfile.LEGACY_POWER) {
            feeding = commandLegacy(shooter, intakeFault ? null : intake, intakeOnly, request, gamepad1.dpad_down);
        } else {
            feeding = commandFeeder(shooter, request, assisted, shotLock, target, still, System.nanoTime());
            if (intake != null && !intakeFault)
                commandIntake(intake, profile, intakeOnly, intakeAndFeed, feeding);
        }
        if (intake != null && !intakeFault) {
            telemetry.addData("Intake commanded power", "%.2f", intake.getCommandedPower());
        }
        telemetry.addData("RT mode / feeding", "%s / %b", assisted ? "Assisted" : "Manual", feeding);

        if (profile == TeleOpProfile.COMPETITION) {
            shooter.show(telemetry);

            long logNow = System.nanoTime();
            boolean ready = shooter.readyToFeed();

            boolean changed =
                    request != lastFeedRequested
                    || feeding != lastFeeding
                    || ready != lastShooterReady;

            if (changed || logNow - lastShooterLogNs >= 50_000_000L) {
                shooter.logTuningSample();

                android.util.Log.i("ITOBOT_SHOOTER",
                    "FEED ms=" + logNow / 1_000_000
                    + " requested=" + request
                    + " permitted=" + feeding
                    + " ready=" + ready);

                lastShooterLogNs = logNow;
                lastFeedRequested = request;
                lastFeeding = feeding;
                lastShooterReady = ready;
            }
        }

        showProfileTelemetry();
        telemetry.addData("Front ToF", !RobotConfig.Safety.FRONT_TOF_VERIFIED ? "OFF"
                : wheels.forwardUnobserved() ? "No valid reading" : wheels.forwardLimited()
                        ? "Limited" : "No intervention");
        telemetry.addData("Frame", "robot-centric");
        telemetry.addData("Heading hold", gamepad1.b && !assisted);
        telemetry.addData("Alliance", alliance);
        telemetry.addData("Camera", cameraStatus);
        telemetry.addData("Aim", !aiming ? "Manual" : !horizontalAim.hasTarget(target, now)
                ? "No valid target - no auto turn" : horizontalAim.isAligned(target, now)
                ? "Aligned" : "Turning");
        telemetry.addData("Aim turn command", "%.2f", aiming ? aimTurn : 0.0);
        if (target.visible) {
            telemetry.addData("Aim target", target.identity);
            telemetry.addData("Aim bearing (deg)", "%.1f", Math.toDegrees(target.bearingRadians));
        }
        telemetry.update();
    }

    static boolean rtOnly(double lt, double rt) {
        return rt > RobotConfig.Intake.TRIGGER_DEADBAND && rt <= 1
                && lt >= 0 && lt <= RobotConfig.Intake.TRIGGER_DEADBAND;
    }

    static boolean commandLegacy(ShooterSubsystem shooter, IntakeSubsystem intake,
                                 boolean intakeOnly, boolean request, boolean reverse) {
        // Commit feeder OFF before changing the intake direction.
        boolean feeding = shooter.feed(request && !reverse && intake != null);
        if (intake != null) {
            if (reverse) intake.update(0.0, 1.0);
            else commandIntake(intake, TeleOpProfile.LEGACY_POWER, intakeOnly, request, feeding);
        }
        return feeding;
    }

    static void commandIntake(IntakeSubsystem intake, TeleOpProfile profile, boolean intakeOnly,
                              boolean rt, boolean feeding) {
        boolean rtIntake = profile.shooterEnabled() ? feeding : rt;
        intake.update(intakeOnly || rtIntake ? 1.0 : 0.0, 0.0);
    }

    static boolean commandFeeder(ShooterSubsystem shooter, boolean request, boolean assisted,
                                 ShotLock lock, TargetObservation target, boolean still, long now) {
        boolean locked = false;
        if (lock != null) {
            if (request && assisted && shooter.readyToFeed()) locked = lock.update(target, now, still);
            else lock.reset();
        }
        // Manual and assisted requests share the selected spin-up and fault checks.
        return shooter.feed(request && (!assisted || locked));
    }

    private void showProfileTelemetry() {
        telemetry.addData("TeleOp profile", profile);
        if (profile == TeleOpProfile.LEGACY_POWER)
            telemetry.addLine("Hold D-pad DOWN to reverse intake (feeder off)");
        telemetry.addData("Lift", liftStatus);
        if (lift != null) {
            telemetry.addLine("Release X/Y at START | X UP / Y DOWN");
            telemetry.addData("Left command", lift.command(0));
            telemetry.addData("Right command", lift.command(1));
            if (!lift.fault().isEmpty()) telemetry.addData("Lift fault", lift.fault());
        }
        telemetry.addData("Shooter/feeder", profile == TeleOpProfile.TEST
                ? "DISABLED (0 power)"
                : "LEGACY OPEN LOOP " + Math.round(RobotConfig.Shooter.TELEOP_POWER * 100) + "% - " + shooter.gate.fault);
    }

    @Override
    public void stop() {
        try {
            if (shooter != null) shooter.stop();
        } finally {
            try {
                if (drive != null) drive.stop();
            } finally {
                try {
                    if (intake != null) intake.stop();
                } finally {
                    if (vision != null) vision.close();
                }
            }
        }
    }
}
