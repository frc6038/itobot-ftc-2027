package org.firstinspires.ftc.teamcode.config;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.vision.VisionMount;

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
        public static final double TELEOP_POWER = .90;
        public static final double AUTO_POWER = .90;
        public static final long LEGACY_SPINUP_MS = 2500;
        // Common shaft. Only the right encoder supplies feedback. No competition defaults.
        public static final double SHARED_TARGET_TPS = 3400.0;
        public static final double RIGHT_TICKS_PER_FLYWHEEL_REV = Double.NaN; // Display only.
        public static final double FEEDFORWARD = 0.003364; // V / (tick/s)
        public static final double KP = 0.0005; // V / (tick/s)
        public static final double KI = 0.001; // V / tick
        public static final double MAX_POWER = 1.0; // Normalized limit in (0, 1].
        public static final boolean VALIDATED = true;
        // Optional per-channel trip levels in amps. NaN leaves telemetry only.
        public static final double LEFT_MAX_AMPS = Double.NaN, RIGHT_MAX_AMPS = Double.NaN;
        public static final double TOLERANCE = .03, RECOVERY = .05;
        public static final long SETTLE_MS = 200, RESPONSE_MS = 500, TRACKING_MS = 4000;
        public static final long MAX_SAMPLE_GAP_MS = 150;
        // Only the unloaded diagnostic may issue these open-loop commands.
        public static final double BASELINE_POWER = .95, PULSE_POWER = .40;
        public static final DcMotor.Direction LEFT_DIRECTION = DcMotor.Direction.FORWARD;
        public static final DcMotor.Direction RIGHT_DIRECTION = DcMotor.Direction.REVERSE;
        public static final DcMotor.Direction FEEDER_DIRECTION = DcMotor.Direction.REVERSE;
    }

    public static final class Lift {
        public static final boolean COMPETITION_ENABLED = true;
        public static final boolean DISCONNECTED_BENCH_TEST = false;
        // Operator confirmed both endpoints and the full path under load on this assembly.
        public static final boolean ASSEMBLED_TRAVEL_VERIFIED = true;
        // Shared direct targets for Main and Test TeleOp.
        public static final double TEST_UP = 1.0;
        public static final double TEST_DOWN = 0.0;
        public static final String LEFT_NAME = "flowerLiftLeft";
        public static final String RIGHT_NAME = "flowerLiftRight";
        public static final int LEFT_SERVO_PORT = 0;
        public static final int RIGHT_SERVO_PORT = 0;
        public static final boolean LEFT_REVERSED = false;
        public static final boolean RIGHT_REVERSED = true;
        // Only applied after operator verification of both DS3230 180 degree units.
        public static final double MIN_PULSE_US = 500;
        public static final double MAX_PULSE_US = 2500;
        public static final double DEGREES_PER_SECOND = 30;
        public static final double FINE_DEGREES_PER_SECOND = 5;
    }


    public static final class Imu {
        public static final String NAME = "imu";
        public static final RevHubOrientationOnRobot.LogoFacingDirection LOGO_DIRECTION =
                RevHubOrientationOnRobot.LogoFacingDirection.DOWN;
        public static final RevHubOrientationOnRobot.UsbFacingDirection USB_DIRECTION =
                RevHubOrientationOnRobot.UsbFacingDirection.RIGHT;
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
        // New minus previous camera position, FTC robot frame (right, forward, up), metres.
        public static final double CAMERA_DX_M = 0, CAMERA_DY_M = -.12, CAMERA_DZ_M = .12;
        // Absolute planar mounts refer to the PREVIOUS camera and the rear launcher.
        // Legacy bearing trims below are not mounting measurements.
        public static final VisionMount CAMERA_MOUNT = VisionMount.UNKNOWN;
        public static final VisionMount SHOOTER_MOUNT = VisionMount.UNKNOWN;
        // Initial tuning assumes an upright camera pointing along the launch direction.
        public static final double AIM_KP = 2.5;
        public static final double AIM_MIN_TURN = 0.22;
        public static final double AIM_MAX_TURN = 0.60;
        public static final double AIM_TOLERANCE_RADIANS = Math.toRadians(2.5);
        public static final double AIM_BEARING_OFFSET_RADIANS = 0.0;
        // LB + RT requires a measured shooting window. RT alone still requires both velocities.
        public static final boolean TELEOP_FEED_VERIFIED = false;
        public static final double MIN_RANGE_METERS = Double.NaN, MAX_RANGE_METERS = Double.NaN;
        // Assist fails safe if the observation is older than this; tune with camera FPS.
        public static final long MAX_TARGET_AGE_NANOS = 100_000_000L;
    }

    public static final class Safety {
        public static final boolean FRONT_TOF_VERIFIED = false;
        public static final String FRONT_LEFT_TOF_NAME = "frontLeftTof";
        public static final String FRONT_RIGHT_TOF_NAME = "frontRightTof";
        // Placeholders requiring field validation; values are intentionally visible rather than hidden.
        public static final double HARD_STOP_METERS = 0.18;
        public static final double SLOWDOWN_START_METERS = 0.55;
    }
}
