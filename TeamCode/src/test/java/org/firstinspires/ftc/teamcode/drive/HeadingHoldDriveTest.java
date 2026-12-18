package org.firstinspires.ftc.teamcode.drive;

import static org.junit.Assert.*;

import org.firstinspires.ftc.teamcode.control.*;
import org.junit.Test;

public class HeadingHoldDriveTest implements HeadingSource, DriveIO {
    private WheelSpeeds wheels;
    private double yaw;

    public void setWheelSpeeds(WheelSpeeds w) {
        wheels = w;
    }

    public void stop() {
        wheels = WheelSpeeds.STOP;
    }

    public double getHeadingRadians() {
        return yaw;
    }

    public void zeroHeading() {
        yaw = 0;
    }

    @Test
    public void ccwDriftCommandsClockwiseAndVetoesShot() {
        DriveSubsystem drive =
                new DriveSubsystem(
                        new MecanumDrive(this),
                        this,
                        new DriveInputProcessor(.05, .5),
                        new HeadingController(1, .3),
                        .04);
        yaw = .1;
        drive.drive(0, 0, 0, false, false, 1, true);
        assertEquals(.1, wheels.frontLeft, 1e-9);
        assertEquals(-.1, wheels.frontRight, 1e-9);
        assertFalse(drive.stationaryCommand());
        drive.drive(0, 0, 0, false, false, 1, false);
        assertTrue(drive.stationaryCommand());
        drive.drive(0, .4, 0, false, false, 1, false, true, 0);
        assertFalse(drive.stationaryCommand());
    }
}
