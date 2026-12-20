package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

@Autonomous(name = "ITOBOT: SHOOT ONLY 10S", group = "Competition")
public final class ShootOnly10S extends OpMode {
    static final long DELAY_MS = 10_000;
    private ShootOnly.Run run;

    @Override public void init() {
        run = ShootOnly.createRun(hardwareMap, DELAY_MS);
        telemetry.addLine("SHOOT ONLY 10S / FIRES AFTER 10 S / NO DRIVE");
    }

    @Override public void start() { run.start(); }

    @Override public void loop() {
        run.step();
        telemetry.addData("SHOOT ONLY 10S", run.status);
    }

    @Override public void stop() {
        if (run != null) run.stop("FTC STOP");
    }
}
