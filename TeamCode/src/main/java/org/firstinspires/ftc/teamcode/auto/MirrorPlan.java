package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.auto.TimedRoute.Phase.*;

/** Competition only. Four reverse lines, with the same signed pivots on both alliances. */
final class MirrorPlan {
    static final TimedRoute.Phase[] PHASES = {DRIVE_P1, DEPART, DRIVE_P2, CORNER, DRIVE_P2, CORNER, PARK};
    static final String[] NAMES = {"TO P1", "TURN P1", "TO P2", "TURN P2", "TO P3", "TURN P3", "TO P4"};
    // X=58.7151 clips the wall FLOWER by 0.2849 in even with the corrected Y.
    final double[] x = {59.5,58.924,39.8268,13.9218,10.0391};
    final double[] y = {136.2089,124.1373,122.0106,131.021,100.7003};
    final double[] heading = new double[4];
    final int[] ms = {0,4200,0,2600,0,4900,0};
    final double initial;

    MirrorPlan(boolean blue) {
        FieldRoute transform = blue ? FieldRoute.BOTH : FieldRoute.IDENTITY;
        initial = transform.heading(90);
        for (int i=0; i<x.length; i++) {
            x[i] = transform.x(x[i]);
            y[i] = transform.y(y[i]);
            if (i == 0) continue;
            double dx = x[i-1]-x[i], dy = y[i-1]-y[i];
            double prior = i == 1 ? initial : heading[i-2];
            heading[i-1] = prior + Math.IEEEremainder(Math.toDegrees(Math.atan2(dy,dx))-prior,360);
            // Scale each matching V3 power profile after removing the ramp/taper loss.
            double reference = i == 1 ? 21.317624 : i == 4 ? 59.972676 : 28.8353;
            int stage = 2*(i-1);
            double powered = 305 + (PHASES[stage].driveMs-305)*Math.hypot(dx,dy)/reference;
            ms[stage] = 20*(int)Math.round(powered/20);
        }
    }

    double target(int stage) { return heading[(stage+1)/2]; }
    double sign(int stage) {
        return stage%2 == 0 ? -1 : Math.signum(target(stage)-target(stage-1));
    }
}
