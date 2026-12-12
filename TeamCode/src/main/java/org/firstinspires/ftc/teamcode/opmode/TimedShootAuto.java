package org.firstinspires.ftc.teamcode.opmode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.control.RevImuHeadingSource;
import org.firstinspires.ftc.teamcode.math.AngleMath;
import org.firstinspires.ftc.teamcode.drive.DriveIntent;
import org.firstinspires.ftc.teamcode.drive.MecanumDrive;
import org.firstinspires.ftc.teamcode.drive.RevMecanumDriveIO;

/** Timed route experiment; does not know or detect the FLOWER's position. */
@Autonomous(name = "ITOBOT: Timed Shoot Test", group = "ITOBOT")
public final class TimedShootAuto extends OpMode {
    private enum Stage { SPINUP, SHOOT, REVERSE, TURN_RIGHT, TURN_BRAKE, FORWARD, DONE }

    private final ElapsedTime stageTimer = new ElapsedTime();
    private Stage stage = Stage.DONE;
    private MecanumDrive drive;
    private DcMotorEx shooterLeft;
    private DcMotorEx shooterRight;
    private DcMotorEx intake;
    private DcMotorEx feeder;
    private RevImuHeadingSource heading;
    private double previousHeading;
    private double rightTurnRadians;
    private String turnStatus = "Not started";
    private double turnSettledSince = Double.NaN;
    private double turnPower;

    @Override
    public void init() {
        drive = new MecanumDrive(new RevMecanumDriveIO(hardwareMap));
        drive.stop();
        heading = new RevImuHeadingSource(hardwareMap);
        shooterLeft = configureMotor(RobotConfig.Shooter.LEFT_NAME, RobotConfig.Shooter.LEFT_DIRECTION);
        shooterRight = configureMotor(RobotConfig.Shooter.RIGHT_NAME, RobotConfig.Shooter.RIGHT_DIRECTION);
        intake = configureMotor(RobotConfig.Intake.NAME, RobotConfig.Intake.DIRECTION);
        feeder = configureMotor(RobotConfig.Shooter.FEEDER_NAME, RobotConfig.Shooter.FEEDER_DIRECTION);
        telemetry.addLine("Timed test: 3s spinup, 5s shoot, reverse, right turn, forward, stop.");
        telemetry.addLine("90-degree right turn uses IMU; translation uses time, no camera/encoder localization.");
    }

    @Override
    public void start() {
        stage = Stage.SPINUP;
        stageTimer.reset();
        applyOutputs();
    }

    @Override
    public void loop() {
        if (stage == Stage.TURN_RIGHT) {
            double currentHeading = heading.getHeadingRadians();
            if (!Double.isFinite(currentHeading)) {
                stage = Stage.DONE;
                turnStatus = "Aborted: invalid IMU";
            } else {
                // IMU yaw increases CCW; a clockwise/right turn is negative yaw.
                rightTurnRadians -= AngleMath.normalizeRadians(currentHeading - previousHeading);
                previousHeading = currentHeading;
                double errorDegrees = RobotConfig.TimedAuto.RIGHT_TURN_DEGREES
                        - Math.toDegrees(rightTurnRadians);
                if (Math.abs(errorDegrees) <= RobotConfig.TimedAuto.RIGHT_TURN_TOLERANCE_DEGREES) {
                    turnPower = 0.0;
                    turnStatus = "Holding angle";
                    if (Double.isNaN(turnSettledSince)) {
                        turnSettledSince = stageTimer.seconds();
                    }
                    if (stageTimer.seconds() - turnSettledSince >= RobotConfig.TimedAuto.TURN_BRAKE_SECONDS) {
                        stage = Stage.TURN_BRAKE;
                        turnStatus = "90-degree target settled";
                        stageTimer.reset();
                    }
                } else {
                    turnSettledSince = Double.NaN;
                    turnStatus = "Correcting angle";
                    double magnitude = Math.min(RobotConfig.TimedAuto.RIGHT_TURN_POWER,
                            Math.max(RobotConfig.TimedAuto.RIGHT_TURN_MIN_POWER,
                                    Math.abs(errorDegrees) * RobotConfig.TimedAuto.RIGHT_TURN_KP));
                    turnPower = Math.copySign(magnitude, errorDegrees);
                }
                if (stage == Stage.TURN_RIGHT
                        && stageTimer.seconds() >= RobotConfig.TimedAuto.RIGHT_TURN_TIMEOUT_SECONDS) {
                    stage = Stage.DONE;
                    turnStatus = "Aborted: turn timed out";
                }
            }
        } else if (stage != Stage.DONE && stageTimer.seconds() >= duration()) {
            switch (stage) {
                case SPINUP: stage = Stage.SHOOT; break;
                case SHOOT: stage = Stage.REVERSE; break;
                case REVERSE:
                    previousHeading = heading.getHeadingRadians();
                    rightTurnRadians = 0.0;
                    turnSettledSince = Double.NaN;
                    turnPower = RobotConfig.TimedAuto.RIGHT_TURN_POWER;
                    stage = Double.isFinite(previousHeading) ? Stage.TURN_RIGHT : Stage.DONE;
                    turnStatus = stage == Stage.TURN_RIGHT ? "Turning right" : "Aborted: invalid IMU";
                    break;
                case TURN_BRAKE: stage = Stage.FORWARD; break;
                default: stage = Stage.DONE; break;
            }
            // Start each stage from now; never skip motion stages after a delayed loop.
            stageTimer.reset();
        }
        applyOutputs();
        telemetry.addData("Auto stage", stage);
        telemetry.addData("Stage seconds", "%.2f", stageTimer.seconds());
        telemetry.addData("Remaining seconds", "%.2f", Math.max(0.0, duration() - stageTimer.seconds()));
        telemetry.addData("Right turn (deg)", "%.1f / %.1f", Math.toDegrees(rightTurnRadians),
                RobotConfig.TimedAuto.RIGHT_TURN_DEGREES);
        telemetry.addData("Turn status", turnStatus);
        telemetry.addData("Turn power", "%.2f", stage == Stage.TURN_RIGHT ? turnPower : 0.0);
        telemetry.update();
    }

    private double duration() {
        switch (stage) {
            case SPINUP: return RobotConfig.TimedAuto.SPINUP_SECONDS;
            case SHOOT: return RobotConfig.TimedAuto.SHOOT_SECONDS;
            case REVERSE: return RobotConfig.TimedAuto.REVERSE_SECONDS;
            case TURN_RIGHT: return RobotConfig.TimedAuto.RIGHT_TURN_TIMEOUT_SECONDS;
            case TURN_BRAKE: return RobotConfig.TimedAuto.TURN_BRAKE_SECONDS;
            case FORWARD: return RobotConfig.TimedAuto.FORWARD_SECONDS;
            default: return 0.0;
        }
    }

    private void applyOutputs() {
        boolean shooting = stage == Stage.SHOOT;
        boolean spinning = stage == Stage.SPINUP || shooting;
        shooterLeft.setPower(spinning ? RobotConfig.Shooter.POWER : 0.0);
        shooterRight.setPower(spinning ? RobotConfig.Shooter.POWER : 0.0);
        intake.setPower(shooting ? RobotConfig.Intake.INTAKE_POWER : 0.0);
        feeder.setPower(shooting ? 1.0 : 0.0);

        switch (stage) {
            case REVERSE:
                drive.drive(new DriveIntent(0.0, -RobotConfig.TimedAuto.REVERSE_POWER, 0.0));
                break;
            case TURN_RIGHT:
                // Same positive rotation as pushing the TeleOp right stick to the right.
                drive.drive(new DriveIntent(0.0, 0.0, turnPower));
                break;
            case FORWARD:
                drive.drive(new DriveIntent(0.0, RobotConfig.TimedAuto.FORWARD_POWER, 0.0));
                break;
            default:
                drive.stop();
        }
    }

    private DcMotorEx configureMotor(String name, DcMotor.Direction direction) {
        DcMotorEx motor = hardwareMap.get(DcMotorEx.class, name);
        motor.setPower(0.0);
        motor.setDirection(direction);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        return motor;
    }

    @Override
    public void stop() {
        if (drive != null) drive.stop();
        if (intake != null) intake.setPower(0.0);
        if (feeder != null) feeder.setPower(0.0);
        if (shooterLeft != null) shooterLeft.setPower(0.0);
        if (shooterRight != null) shooterRight.setPower(0.0);
        stage = Stage.DONE;
    }
}
