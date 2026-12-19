package org.firstinspires.ftc.teamcode.control;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.config.RobotConfig;

/** Universal FTC IMU implementation configured once from RobotConfig. */
public final class RevImuHeadingSource implements HeadingSource {
    private final IMU imu;
    private final boolean initialized;
    private long lastAcquisition, lastChange;
    private double lastYaw, yawRate = Double.NaN;

    public double yawRateRadiansPerSecond() { return yawRate; }

    public boolean settledForShot() {
        return Double.isFinite(checkedHeadingRadians(System.nanoTime()))
                && Math.abs(yawRate) < Math.toRadians(5);
    }

    /** Reject failed initialization and frozen packets for autonomous use. */
    public double checkedHeadingRadians(long now) {
        if (!initialized) return Double.NaN;
        org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles packet =
                imu.getRobotYawPitchRollAngles();
        if (packet == null) return Double.NaN;
        long stamp = packet.getAcquisitionTime();
        long afterRead = System.nanoTime();
        if (stamp <= 0 || stamp < lastAcquisition || stamp > afterRead
                || afterRead - stamp > 250_000_000L) return Double.NaN;
        double yaw = packet.getYaw(AngleUnit.RADIANS);
        if (stamp != lastAcquisition) {
            long dt = stamp - lastAcquisition;
            yawRate = lastAcquisition == 0 || dt > 250_000_000L ? Double.NaN
                    : org.firstinspires.ftc.teamcode.math.AngleMath.normalizeRadians(yaw - lastYaw)
                            / (dt * 1e-9);
            lastYaw = yaw;
            lastAcquisition = stamp;
            lastChange = now;
        }
        return now - lastChange > 250_000_000L ? Double.NaN : yaw;
    }

    public RevImuHeadingSource(HardwareMap hardwareMap) {
        this(hardwareMap, RobotConfig.Imu.NAME, new RevHubOrientationOnRobot(
                RobotConfig.Imu.LOGO_DIRECTION, RobotConfig.Imu.USB_DIRECTION));
    }

    public RevImuHeadingSource(HardwareMap hardwareMap, String name, RevHubOrientationOnRobot orientation) {
        imu = hardwareMap.get(IMU.class, name);
        initialized = imu.initialize(new IMU.Parameters(orientation));
    }

    @Override
    public double getHeadingRadians() {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
    }

    @Override
    public void zeroHeading() {
        imu.resetYaw();
    }
}
