package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.auto.FieldRoute.*;

enum CompetitionVariant {
    RED_NORMAL(IDENTITY, true), RED_MIRROR(Y, true),
    BLUE_NORMAL(BOTH, true), BLUE_MIRROR(X, true),
    RED_PARK(IDENTITY, false), RED_PARK_MIRROR(Y, false),
    BLUE_PARK(BOTH, false), BLUE_PARK_MIRROR(X, false);

    final FieldRoute field;
    final boolean scoring;
    final String alliance, side, target, label;

    CompetitionVariant(FieldRoute field, boolean scoring) {
        this.field = field;
        this.scoring = scoring;
        alliance = field.flipX ? "BLUE" : "RED";
        side = field.flipY ? "SCORING" : "AUDIENCE";
        // Only the near CELL is a candidate. Streaming, roll and freshness are checked by VisionIO.
        target = scoring ? alliance + " " + side : "NONE";
        label = "ITOBOT: " + name().replace('_', ' ');
    }

    boolean enabled() {
        // Fig. 10-2. The other two approaches also terminate near a FLOWER.
        return field.reachesLoadingZone()
                && (!scoring || target.equals("RED AUDIENCE") || target.equals("BLUE SCORING"));
    }
}
