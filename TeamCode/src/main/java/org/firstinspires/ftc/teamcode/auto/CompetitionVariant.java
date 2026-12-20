package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.auto.FieldRoute.*;

enum CompetitionVariant {
    RED_NORMAL(IDENTITY, true), RED_MIRROR(Y, true),
    BLUE_NORMAL(BOTH, true), BLUE_MIRROR(X, true),
    RED_PARK(IDENTITY, false), RED_PARK_MIRROR(Y, false),
    BLUE_PARK(BOTH, false), BLUE_PARK_MIRROR(X, false);

    final FieldRoute field;
    final VariantPath path;
    final boolean scoring;
    final String alliance, side, target, label;

    CompetitionVariant(FieldRoute field, boolean scoring) {
        this.field = field;
        path = new VariantPath(field);
        this.scoring = scoring;
        alliance = field.flipX ? "BLUE" : "RED";
        side = field.flipY ? "SCORING" : "AUDIENCE";
        // The starting wall determines reachability. VisionIO checks the current HIVE orientation.
        target = scoring ? alliance + " " + side : "NONE";
        label = "ITOBOT: " + name().replace('_', ' ');
    }

    // Standard HIVE orientation leaves the mirror starts without a guaranteed active cell.
    boolean directScoring() { return scoring && !path.mirror; }

    boolean enabled() {
        return path.reachesLoadingZone();
    }

    String blockReason() {
        return "Outside loading zone";
    }
}
