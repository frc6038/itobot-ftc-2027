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
        // Fig. 10-2. Only the normal approach faces the staged upward CELL.
        target = scoring && !path.mirror ? alliance + " " + side : "NONE";
        label = "ITOBOT: " + name().replace('_', ' ');
    }

    boolean enabled() {
        return path.reachesLoadingZone() && !(scoring && path.mirror);
    }

    String blockReason() {
        return !path.reachesLoadingZone() ? "Outside loading zone"
                : "Near CELL inactive - select " + alliance + " PARK MIRROR";
    }
}
