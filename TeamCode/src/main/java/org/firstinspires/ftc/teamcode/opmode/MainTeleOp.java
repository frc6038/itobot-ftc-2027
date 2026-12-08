package org.firstinspires.ftc.teamcode.opmode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.mechanisms.intake.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.mechanisms.intake.RevIntakeIO;
import org.firstinspires.ftc.teamcode.control.HeadingController;
import org.firstinspires.ftc.teamcode.control.HorizontalAimController;
import org.firstinspires.ftc.teamcode.control.RevImuHeadingSource;
import org.firstinspires.ftc.teamcode.drive.DriveInputProcessor;
import org.firstinspires.ftc.teamcode.drive.DriveSubsystem;
import org.firstinspires.ftc.teamcode.drive.MecanumDrive;
import org.firstinspires.ftc.teamcode.drive.RevMecanumDriveIO;
import org.firstinspires.ftc.teamcode.vision.TargetObservation;
import org.firstinspires.ftc.teamcode.vision.VisionPortalVisionIO;

/** Competition teleop intentionally orchestrates configured subsystems rather than containing drive math. */
@TeleOp(name = "ITOBOT: Main TeleOp", group = "ITOBOT")
public final class MainTeleOp extends OpMode {
    private DriveSubsystem drive;
    private IntakeSubsystem intake;
    private DcMotorEx shooterLeft;
    private DcMotorEx shooterRight;
    private DcMotorEx feeder;
    private VisionPortalVisionIO vision;
    private HorizontalAimController horizontalAim;
    private String alliance = "NOT SELECTED";
    private String cameraStatus = "Unavailable";

    @Override
    public void init() {
        RevImuHeadingSource heading = new RevImuHeadingSource(hardwareMap);
        drive = new DriveSubsystem(new MecanumDrive(new RevMecanumDriveIO(hardwareMap)), heading,
                new DriveInputProcessor(RobotConfig.Drive.INPUT_DEADBAND, RobotConfig.Drive.CUBIC_WEIGHT),
                new HeadingController(RobotConfig.Heading.KP, RobotConfig.Heading.MAX_CORRECTION),
                RobotConfig.Drive.MANUAL_ROTATION_THRESHOLD);
        if (RobotConfig.Intake.ENABLED) {
            intake = new IntakeSubsystem(
                    new RevIntakeIO(hardwareMap),
                    RobotConfig.Intake.INTAKE_POWER,
                    RobotConfig.Intake.OUTTAKE_POWER,
                    RobotConfig.Intake.TRIGGER_DEADBAND
            );
        }
        shooterLeft = hardwareMap.get(DcMotorEx.class, RobotConfig.Shooter.LEFT_NAME);
        shooterRight = hardwareMap.get(DcMotorEx.class, RobotConfig.Shooter.RIGHT_NAME);
        feeder = hardwareMap.get(DcMotorEx.class, RobotConfig.Shooter.FEEDER_NAME);
        configureMotor(shooterLeft, RobotConfig.Shooter.LEFT_DIRECTION);
        configureMotor(shooterRight, RobotConfig.Shooter.RIGHT_DIRECTION);
        configureMotor(feeder, RobotConfig.Shooter.FEEDER_DIRECTION);

        horizontalAim = new HorizontalAimController(RobotConfig.Vision.AIM_KP,
                RobotConfig.Vision.AIM_MAX_TURN, RobotConfig.Vision.AIM_TOLERANCE_RADIANS,
                RobotConfig.Vision.AIM_BEARING_OFFSET_RADIANS, RobotConfig.Vision.MAX_TARGET_AGE_NANOS);
        try {
            vision = new VisionPortalVisionIO(hardwareMap);
            cameraStatus = "Configured (waiting for frames)";
        } catch (RuntimeException error) {
            cameraStatus = "Unavailable: " + error.getMessage();
        }

        telemetry.addData("Intake", intake != null ? "Ready" : "Disabled");
        telemetry.addLine("X: intake; Y: intake + feeder; hold LT: reverse intake");
        telemetry.addLine("Conflicting intake controls stop intake and feeder; shooters start at full power");
        telemetry.addLine("Drive ready: robot-centric; A zeroes heading; RB precision; B heading hold");
        telemetry.addLine("Before START: D-pad left RED / right BLUE. Hold LB to aim horizontally.");
        telemetry.addData("Camera", cameraStatus);
    }

    @Override
    public void init_loop() {
        if (gamepad1.dpad_left) {
            alliance = "RED";
        } else if (gamepad1.dpad_right) {
            alliance = "BLUE";
        }
        telemetry.addLine("D-pad left: RED; D-pad right: BLUE");
        telemetry.addData("Alliance", alliance);
        telemetry.addData("Camera", cameraStatus);
        telemetry.addLine("Hold LB: horizontal aim; X intake; Y intake + feeder; hold LT reverse");
        telemetry.update();
    }

    @Override
    public void start() {
        shooterLeft.setPower(RobotConfig.Shooter.POWER);
        shooterRight.setPower(RobotConfig.Shooter.POWER);
    }

    @Override
    public void loop() {
        if (gamepad1.a) {
            drive.zeroHeading();
        }
        long now = System.nanoTime();
        TargetObservation target = vision == null ? TargetObservation.NONE
                : vision.getScorableTarget(alliance, now);
        // Moving the right stick overrides the assist immediately, even with LB held.
        boolean aiming = gamepad1.left_bumper
                && Math.abs(gamepad1.right_stick_x) <= RobotConfig.Drive.INPUT_DEADBAND;
        drive.drive(gamepad1.left_stick_x, -gamepad1.left_stick_y, gamepad1.right_stick_x,
                false, gamepad1.right_bumper, RobotConfig.Drive.PRECISION_SCALE,
                gamepad1.b && !gamepad1.left_bumper,
                aiming, horizontalAim.calculate(target, now));
        boolean feed = updateIntakeControls(intake, gamepad1.left_trigger, gamepad1.right_trigger,
                gamepad1.x);
        feeder.setPower(feed ? 1.0 : 0.0);
        if (intake != null) {
            telemetry.addData(
                    "Intake commanded power",
                    "%.2f",
                    intake.getCommandedPower()
            );
        }
        telemetry.addData("Feeder", feed ? "On" : "Off");

        telemetry.addData("Frame", "robot-centric");
        telemetry.addData("Heading hold", gamepad1.b && !gamepad1.left_bumper);
        telemetry.addData("Alliance", alliance);
        telemetry.addData("Camera", cameraStatus);
        telemetry.addData("Aim", !aiming ? "Manual" : !horizontalAim.hasTarget(target, now)
                ? "No valid target - no auto turn" : horizontalAim.isAligned(target, now)
                ? "Aligned" : "Turning");
        if (target.visible) {
            telemetry.addData("Aim target", target.identity);
            telemetry.addData("Aim bearing (deg)", "%.1f", Math.toDegrees(target.bearingRadians));
        }
        telemetry.update();
    }

    static boolean updateIntakeControls(IntakeSubsystem intake, double leftTrigger, double rightTrigger,
            boolean reverse) {
        if (intake == null) {
            return false;
        }
        if (!Double.isFinite(leftTrigger) || !Double.isFinite(rightTrigger)) {
            intake.stop();
            return false;
        }
        final double deadband = RobotConfig.Intake.TRIGGER_DEADBAND;
	final boolean forward = leftTrigger > deadband;
	final boolean feed = rightTrigger > deadband;

	if((forward && feed) || (reverse && (forward || feed)))
	{
	    intake.stop();
	    return false;
	}
	intake.update(
	    forward || feed ? 1.0 : 0.0,
	    reverse ? 1.0 : 0.0
	);

	return feed && !reverse;
    }

    private static void configureMotor(DcMotorEx motor, DcMotor.Direction direction) {
        motor.setPower(0.0);
        motor.setDirection(direction);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    @Override
    public void stop() {
        try {
            if (drive != null) {
                drive.stop();
            }
        } finally {
            if (intake != null) {
                intake.stop();
            }
            if (feeder != null) {
                feeder.setPower(0.0);
            }
            if (shooterLeft != null) {
                shooterLeft.setPower(0.0);
            }
            if (shooterRight != null) {
                shooterRight.setPower(0.0);
            }
            if (vision != null) {
                vision.close();
            }
        }
    }
}
