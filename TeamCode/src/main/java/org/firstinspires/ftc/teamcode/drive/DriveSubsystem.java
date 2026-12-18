package org.firstinspires.ftc.teamcode.drive;

import org.firstinspires.ftc.teamcode.control.HeadingController;
import org.firstinspires.ftc.teamcode.control.HeadingSource;

/** Coordinates shaping, optional field frame, and heading hold before writing a MecanumDrive. */
public final class DriveSubsystem {
    private final MecanumDrive drive;
    private final HeadingSource headingSource;
    private final DriveInputProcessor inputProcessor;
    private final HeadingController headingController;
    private final double manualRotationThreshold;
    private boolean stationaryCommand;

    public boolean stationaryCommand() { return stationaryCommand; }

    public DriveSubsystem(MecanumDrive drive, HeadingSource headingSource, DriveInputProcessor inputProcessor,
                          HeadingController headingController, double manualRotationThreshold) {
        this.drive = drive;
        this.headingSource = headingSource;
        this.inputProcessor = inputProcessor;
        this.headingController = headingController;
        this.manualRotationThreshold = manualRotationThreshold;
        headingController.captureCurrentHeading(headingSource.getHeadingRadians());
    }

    public void drive(double rawStrafe, double rawForward, double rawRotation, boolean fieldCentric,
                      boolean precisionMode, double precisionScale, boolean headingHoldEnabled) {
        drive(rawStrafe, rawForward, rawRotation, fieldCentric, precisionMode, precisionScale,
                headingHoldEnabled, false, 0.0);
    }

    public void drive(double rawStrafe, double rawForward, double rawRotation, boolean fieldCentric,
                      boolean precisionMode, double precisionScale, boolean headingHoldEnabled,
                      boolean aimEnabled, double aimRotation) {
        double heading = headingSource.getHeadingRadians();
        DriveIntent intent = inputProcessor.process(rawStrafe, rawForward, rawRotation, precisionMode, precisionScale);
        if (aimEnabled) {
            // Camera output is already tuned and limited: do not apply joystick shaping to it.
            headingController.captureCurrentHeading(heading);
            intent = intent.withRotation(Double.isFinite(aimRotation) ? aimRotation : 0.0);
        } else if (Math.abs(intent.rotation) > manualRotationThreshold || !headingHoldEnabled) {
            headingController.captureCurrentHeading(heading);
        } else {
            // IMU/controller use CCW positive, while the mixer turns clockwise positive.
            intent = intent.withRotation(-headingController.calculate(heading));
        }
        stationaryCommand = intent.forward == 0 && intent.strafe == 0 && intent.rotation == 0;
        drive.drive(fieldCentric ? FieldCentricTransform.toRobotCentric(intent, heading) : intent);
    }

    public void zeroHeading() {
        headingSource.zeroHeading();
        headingController.captureCurrentHeading(headingSource.getHeadingRadians());
    }

    public void stop() {
        drive.stop();
    }
}
