package org.firstinspires.ftc.teamcode.opmode;

/** Profile-specific lift access and shooter/feeder outputs. */
enum TeleOpProfile {
    COMPETITION, TEST;

    boolean liftEnabled(boolean competitionEnabled, boolean bench, boolean travelVerified) {
        if (this == TEST) return bench || travelVerified;
        return competitionEnabled && !bench && travelVerified;
    }

    boolean shooterEnabled() {
        return this == COMPETITION;
    }

    double feederPower(boolean intakeAndFeedRequested) {
        return this == COMPETITION && intakeAndFeedRequested ? 1.0 : 0.0;
    }
}
