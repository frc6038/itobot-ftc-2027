package org.firstinspires.ftc.teamcode.drive;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.util.MathUtil;
import org.firstinspires.ftc.teamcode.safety.CollisionGuard;
import org.firstinspires.ftc.teamcode.safety.RevDistanceSensorIO;

/** REV adapter: this is where physical motor polarity belongs, never in mecanum mixing. */
public final class RevMecanumDriveIO implements DriveIO {
    private final DcMotorEx frontLeft;
    private final DcMotorEx frontRight;
    private final DcMotorEx rearLeft;
    private final DcMotorEx rearRight;
    private final DcMotorEx[] motors;
    private int[] previousShotSample;
    private CollisionGuard guard;
    private RevDistanceSensorIO leftTof, rightTof;
    private boolean limited, frontUnknown;

    public boolean autonomousChannelsReady() {
        for (int i = 0; i < motors.length; i++) {
            if (!motors[i].isMotorEnabled() || motors[i].getMode() != DcMotor.RunMode.RUN_WITHOUT_ENCODER)
                return false;
            for (int j = 0; j < i; j++) if (motors[i] == motors[j]) return false;
        }
        return true;
    }

    public boolean forwardUnobserved() { return frontUnknown; }

    public boolean forwardLimited() { return limited; }

    /** Raw counts suffice for a standstill veto. Never infer a field pose from these. */
    public boolean wheelsStopped() {
        return wheelsStopped(4);
    }

    public boolean wheelsStopped(int required) {
        int[] current = positions(required);
        boolean still = java.util.Arrays.equals(previousShotSample, current);
        previousShotSample = current;
        return still;
    }

    public int[] positions() {
        return positions(4);
    }

    public int[] positions(int required) {
        if (required != 3 && required != 4) throw new IllegalArgumentException("Encoder layout");
        int[] values = new int[required];
        readPositions(values);
        return values;
    }

    public void readPositions(int[] values) {
        if (values.length != 3 && values.length != 4) throw new IllegalArgumentException("Encoder layout");
        for (int i = 0; i < values.length; i++) values[i] = motors[i].getCurrentPosition();
    }

    public double currentAmps(int i) { return motors[i].getCurrent(CurrentUnit.AMPS); }

    public double velocity(int i) { return motors[i].getVelocity(); }

    public RevMecanumDriveIO(HardwareMap hardwareMap) {
        this(hardwareMap, RobotConfig.Drive.FRONT_LEFT_NAME, RobotConfig.Drive.FRONT_RIGHT_NAME,
                RobotConfig.Drive.REAR_LEFT_NAME, RobotConfig.Drive.REAR_RIGHT_NAME,
                RobotConfig.Drive.FRONT_LEFT_DIRECTION, RobotConfig.Drive.FRONT_RIGHT_DIRECTION,
                RobotConfig.Drive.REAR_LEFT_DIRECTION, RobotConfig.Drive.REAR_RIGHT_DIRECTION,
                RobotConfig.Drive.USE_ENCODERS);
        if (RobotConfig.Safety.FRONT_TOF_VERIFIED) {
            guard = new CollisionGuard(RobotConfig.Safety.HARD_STOP_METERS,
                    RobotConfig.Safety.SLOWDOWN_START_METERS);
            leftTof = new RevDistanceSensorIO(hardwareMap, RobotConfig.Safety.FRONT_LEFT_TOF_NAME);
            rightTof = new RevDistanceSensorIO(hardwareMap, RobotConfig.Safety.FRONT_RIGHT_TOF_NAME);
        }
    }

    public RevMecanumDriveIO(HardwareMap hardwareMap, String frontLeftName, String frontRightName,
                             String rearLeftName, String rearRightName, DcMotor.Direction frontLeftDirection,
                             DcMotor.Direction frontRightDirection, DcMotor.Direction rearLeftDirection,
                             DcMotor.Direction rearRightDirection, boolean useEncoders) {
        frontLeft = hardwareMap.get(DcMotorEx.class, frontLeftName);
        frontRight = hardwareMap.get(DcMotorEx.class, frontRightName);
        rearLeft = hardwareMap.get(DcMotorEx.class, rearLeftName);
        rearRight = hardwareMap.get(DcMotorEx.class, rearRightName);
        motors = new DcMotorEx[]{frontLeft, frontRight, rearLeft, rearRight};
        stop();
        configure(frontLeft, frontLeftDirection, useEncoders);
        configure(frontRight, frontRightDirection, useEncoders);
        configure(rearLeft, rearLeftDirection, useEncoders);
        configure(rearRight, rearRightDirection, useEncoders);
    }

    private static void configure(DcMotorEx motor, DcMotor.Direction direction, boolean useEncoders) {
        motor.setDirection(direction);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(useEncoders ? DcMotor.RunMode.RUN_USING_ENCODER : DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    @Override
    public void setWheelSpeeds(WheelSpeeds wheelSpeeds) {
        apply(wheelSpeeds, false);
    }

    public void setAutonomousWheelSpeeds(WheelSpeeds wheelSpeeds) {
        try {
            AutoDrive.check(wheelSpeeds);
            apply(wheelSpeeds, true);
        } catch (RuntimeException e) {
            stop();
            throw e;
        }
    }

    // Only a left translation with a small heading trim. Other autos still use AutoDrive.check.
    public static void checkShootTaxiLeft(WheelSpeeds w) {
        double left = (w.frontRight + w.rearLeft) / 2;
        double trim = (w.rearLeft - w.frontRight) / 2;
        if (!(w.frontLeft == -w.frontRight && w.rearRight == -w.rearLeft
                && left >= 0 && left <= .300001 && Math.abs(trim) <= .100001
                && Math.abs(trim) <= left && Math.max(w.frontRight, w.rearLeft) <= .40))
            throw new IllegalArgumentException("Invalid SHOOT TAXI left demand");
    }

    public void setShootTaxiLeft(WheelSpeeds w) {
        try {
            checkShootTaxiLeft(w);
            apply(w, true);
        } catch (RuntimeException e) {
            stop();
            throw e;
        }
    }

    private void apply(WheelSpeeds wheelSpeeds, boolean autonomous) {
        limited = frontUnknown = false;
        if (!Double.isFinite(wheelSpeeds.frontLeft + wheelSpeeds.frontRight
                + wheelSpeeds.rearLeft + wheelSpeeds.rearRight)) {
            stop();
            throw new IllegalArgumentException("Non-finite drive command");
        }
        if (guard != null && wheelSpeeds.frontLeft + wheelSpeeds.frontRight
                + wheelSpeeds.rearLeft + wheelSpeeds.rearRight > 1e-9) {
            double left = leftTof.getDistanceMeters(), right = rightTof.getDistanceMeters();
            frontUnknown = !Double.isFinite(left) && !Double.isFinite(right);
            WheelSpeeds safe = guard.limit(wheelSpeeds, left, right);
            limited = safe != wheelSpeeds;
            if (autonomous && (limited || frontUnknown)) {
                stop();
                return;
            }
            wheelSpeeds = safe;
        }
        frontLeft.setPower(MathUtil.clamp(wheelSpeeds.frontLeft, -1.0, 1.0));
        frontRight.setPower(MathUtil.clamp(wheelSpeeds.frontRight, -1.0, 1.0));
        rearLeft.setPower(MathUtil.clamp(wheelSpeeds.rearLeft, -1.0, 1.0));
        rearRight.setPower(MathUtil.clamp(wheelSpeeds.rearRight, -1.0, 1.0));
    }

    @Override
    public void stop() {
        try { frontLeft.setPower(0); } finally {
            try { frontRight.setPower(0); } finally {
                try { rearLeft.setPower(0); } finally { rearRight.setPower(0); }
            }
        }
    }
}
