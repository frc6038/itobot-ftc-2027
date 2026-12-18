package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "ITOBOT: Auto Competition", group = "ITOBOT")
public final class AutoCompetition extends AutoBase {
    public AutoCompetition() {
        super(Mission.Mode.COMPETITION);
    }
}
