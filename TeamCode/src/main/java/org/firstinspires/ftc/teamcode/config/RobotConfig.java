package org.firstinspires.ftc.teamcode.config;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;

/** One deliberately visible place for robot-specific names, polarity, mounting, and tuning. */
public final class RobotConfig {
    private RobotConfig() {
    }

    public static final class Drive {
        public static final String FRONT_LEFT_NAME = "frontLeft";
        public static final String FRONT_RIGHT_NAME = "frontRight";
        public static final String REAR_LEFT_NAME = "rearLeft";
        public static final String REAR_RIGHT_NAME = "rearRight";
        // Verify these with Drive Motor Direction Diagnostic before the first powered drive test.
        public static final DcMotor.Direction FRONT_LEFT_DIRECTION = DcMotor.Direction.FORWARD;
        public static final DcMotor.Direction FRONT_RIGHT_DIRECTION = DcMotor.Direction.REVERSE;
        public static final DcMotor.Direction REAR_LEFT_DIRECTION = DcMotor.Direction.FORWARD;
        public static final DcMotor.Direction REAR_RIGHT_DIRECTION = DcMotor.Direction.REVERSE;
        public static final boolean USE_ENCODERS = false;
        public static final double INPUT_DEADBAND = 0.05;
        public static final double CUBIC_WEIGHT = 0.55;
        public static final double PRECISION_SCALE = 0.35;
        public static final double MANUAL_ROTATION_THRESHOLD = 0.04;
    }

    public static final class Intake {
        public static final boolean ENABLED = true;
        public static final String NAME = "intake";
        public static final DcMotor.Direction DIRECTION =
                DcMotor.Direction.FORWARD;

        public static final double INTAKE_POWER = 1.0;
        public static final double OUTTAKE_POWER = 0.25;
        public static final double TRIGGER_DEADBAND = 0.10;
    }

    public static final class Shooter {
        public static final String LEFT_NAME = "shooterLeft";
        public static final String RIGHT_NAME = "shooterRight";
        public static final String FEEDER_NAME = "feeder";
        public static final double POWER = 0.95;
        public static final DcMotor.Direction LEFT_DIRECTION = DcMotor.Direction.FORWARD;
        public static final DcMotor.Direction RIGHT_DIRECTION = DcMotor.Direction.REVERSE;
        public static final DcMotor.Direction FEEDER_DIRECTION = DcMotor.Direction.REVERSE;
    }

    public static final class TimedAuto {
        public static final double SPINUP_SECONDS = 3.0;
        public static final double SHOOT_SECONDS = 5.0;
        public static final double REVERSE_POWER = 1.0;
        public static final double REVERSE_SECONDS = 0.8;
        public static final double RIGHT_TURN_POWER = 1.0;
        public static final double RIGHT_TURN_MIN_POWER = 0.40;
        public static final double RIGHT_TURN_KP = 0.025; // Power per degree of remaining error.
        public static final double RIGHT_TURN_TOLERANCE_DEGREES = 2.0;
        public static final double RIGHT_TURN_DEGREES = 90.0;
        public static final double RIGHT_TURN_TIMEOUT_SECONDS = 4.0;
        public static final double TURN_BRAKE_SECONDS = 0.25;
        public static final double FORWARD_POWER = 0.90;
        public static final double FORWARD_SECONDS = 1.5;
    }

    public static final class Imu {
        public static final String NAME = "imu";
        public static final RevHubOrientationOnRobot.LogoFacingDirection LOGO_DIRECTION =
                RevHubOrientationOnRobot.LogoFacingDirection.UP;
        public static final RevHubOrientationOnRobot.UsbFacingDirection USB_DIRECTION =
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;
    }

    public static final class Heading {
        // Equivalent to the former 0.02/degree baseline; tune only after physical testing.
        public static final double KP = 0.02 * 180.0 / Math.PI;
        public static final double MAX_CORRECTION = 0.30;
    }

    public static final class Otos {
        public static final String NAME = "otos";
        public static final double OFFSET_X_METERS = 0.0;
        public static final double OFFSET_Y_METERS = 0.0;
        public static final double OFFSET_HEADING_RADIANS = 0.0;
        public static final double LINEAR_SCALAR = 1.0;
        public static final double ANGULAR_SCALAR = 1.0;
    }

    public static final class Vision {
        public static final String CAMERA_NAME = "Webcam 1";
        // Initial tuning assumes an upright camera pointing along the launch direction.
        public static final double AIM_KP = 2.5;
        public static final double AIM_MIN_TURN = 0.22;
        public static final double AIM_MAX_TURN = 0.60;
        public static final double AIM_TOLERANCE_RADIANS = Math.toRadians(2.5);
        public static final double AIM_BEARING_OFFSET_RADIANS = 0.0;
        // Assist fails safe if the observation is older than this; tune with camera FPS.
        public static final long MAX_TARGET_AGE_NANOS = 100_000_000L;
    }

    public static final class Safety {
        public static final String FRONT_LEFT_TOF_NAME = "frontLeftTof";
        public static final String FRONT_RIGHT_TOF_NAME = "frontRightTof";
        // Placeholders requiring field validation; values are intentionally visible rather than hidden.
        public static final double HARD_STOP_METERS = 0.18;
        public static final double SLOWDOWN_START_METERS = 0.55;
    }
}
