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

    /** Reject failed initialization and frozen packets for autonomous use. */
    public double checkedHeadingRadians(long now) {
        if (!initialized) return Double.NaN;
        org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles packet =
                imu.getRobotYawPitchRollAngles();
        long stamp = packet.getAcquisitionTime();
        if (stamp <= 0 || stamp < lastAcquisition) return Double.NaN;
        if (stamp != lastAcquisition) {
            lastAcquisition = stamp;
            lastChange = now;
        }
        return now - lastChange > 250_000_000L ? Double.NaN : packet.getYaw(AngleUnit.RADIANS);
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
