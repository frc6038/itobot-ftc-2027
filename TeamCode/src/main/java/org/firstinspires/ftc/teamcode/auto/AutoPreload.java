package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "ITOBOT: Auto Preload", group = "ITOBOT")
public final class AutoPreload extends AutoBase {
    public AutoPreload() {
        super(Mission.Mode.PRELOAD);
    }
}
