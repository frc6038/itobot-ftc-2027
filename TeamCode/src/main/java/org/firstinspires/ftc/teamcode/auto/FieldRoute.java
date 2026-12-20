package org.firstinspires.ftc.teamcode.auto;

import org.firstinspires.ftc.teamcode.auto.TimedRoute.Phase;

/** Nominal inches from the red audience corner, CCW from +X. Never wrap IMU targets. */
enum FieldRoute {
    IDENTITY(false, false), X(true, false), Y(false, true), BOTH(true, true);

    final boolean flipX, flipY;
    final int turnSign;

    FieldRoute(boolean x, boolean y) {
        flipX = x;
        flipY = y;
        turnSign = x == y ? 1 : -1;
    }

    double x(double value) { return flipX ? 144 - value : value; }
    double y(double value) { return flipY ? 144 - value : value; }
    double heading(double degrees) { return (flipX ? 180 : 0) + turnSign * degrees; }
    double power(Phase phase) { return phase.power * (phase.turn() ? turnSign : 1); }

    // Fig. 9-2. Nominal zone against the side wall, one tile from the far corner.
    boolean reachesLoadingZone() {
        double wall = x(10.9649);
        double along = y(97.3269);
        if (flipX) {
            wall = 144 - wall;
            along = 144 - along;
        }
        return wall >= 0 && wall <= 11 && along >= 96 && along <= 120;
    }
}
