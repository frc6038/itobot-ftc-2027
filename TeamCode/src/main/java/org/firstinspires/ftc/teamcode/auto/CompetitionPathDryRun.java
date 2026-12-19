package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.vision.VisionMount;

@Autonomous(name = "ITOBOT: Competition Path Dry Run", group = "Diagnostics")
public final class CompetitionPathDryRun extends VisionCrossTest {
    // Only a successful, stationary measurement supplies ticks. Never persist approval.
    private static double measuredTicks;
    private static int mm, fullIndex;
    static double measuredScale() {
        return DryRoute.measuredScale(mm, measuredTicks);
    }

    private static final DryRoute.Segment[] FULL = {DryRoute.Segment.P1, DryRoute.Segment.P4,
            DryRoute.Segment.P5, DryRoute.Segment.P6, DryRoute.Segment.PARK};
    private static final DryRoute.Segment[] SEGMENTS = DryRoute.Segment.values();
    private int selection, target;
    private boolean pressed = true, approved;

    private DryRoute.Segment segment() {
        return selection == SEGMENTS.length ? FULL[fullIndex] : SEGMENTS[selection];
    }

    @Override
    void configure() {
        approved = false;
        cross = new VisionCross(target, VisionCross.Frame.CAMERA, VisionMount.UNKNOWN,
                VisionMount.UNKNOWN, 0, new DryRoute(segment(), mm, measuredTicks));
    }

    @Override
    public void init_loop() {
        int select = (gamepad1.dpad_right ? 1 : 0) - (gamepad1.dpad_left ? 1 : 0);
        int change = (gamepad1.dpad_up ? 1 : 0) - (gamepad1.dpad_down ? 1 : 0);
        boolean input = select != 0 || change != 0 || gamepad1.x || gamepad1.y || gamepad1.b;
        if (input && !pressed) {
            if (gamepad1.b) {
                fullIndex = 0;
                configure();
            } else if (select != 0 || change != 0 || gamepad1.x) {
                selection = (selection + select + SEGMENTS.length + 1) % (SEGMENTS.length + 1);
                if (gamepad1.x) target = (target + 1) % VisionCross.IDS.length;
                int increment = gamepad1.left_bumper ? 100 : gamepad1.right_bumper ? 10 : 1;
                if (change != 0) fullIndex = 0;
                mm = Math.max(0, Math.min(999, mm + change * increment));
                configure();
            } else if (gamepad1.y && !cross.done())
                approved = segment().first == 0 || gamepad1.right_trigger > .8;
        }
        pressed = input;
        Pose p = segment().origin();
        telemetry.addData("RED route", (selection == SEGMENTS.length ? "FULL staged " : "") + segment());
        telemetry.addData("Start in/in/deg", segment().first == 0 ? "Clear straight lane"
                : p.getX() + " / " + p.getY() + " / " + Math.toDegrees(p.getHeading()));
        telemetry.addData("Travel mm / measured ticks", "%d / %.2f", mm, measuredTicks);
        telemetry.addData("X target", cross.id);
        telemetry.addLine("Left/right route. Up/down mm (LB 100, RB 10). B reset FULL.");
        telemetry.addLine("No ToF. Y measure. RT+Y confirm placement + clear full pivot circles.");
        if (segment().align) telemetry.addData("Rear shot heading deg", "%.4f",
                Math.toDegrees(Route.shootingHeading(segment().last)));
        telemetry.addData("Gate", cross.done() ? cross.reason : approved ? "Approved" : "Await Y");
        preview();
    }

    @Override
    String setup() {
        return " segment=" + segment() + " full=" + (selection == SEGMENTS.length)
                + " mm=" + mm + " measuredTicks=" + measuredTicks + " approved=" + approved;
    }

    @Override
    public void start() {
        if (!approved && !cross.done()) cross.abort("Placement / measurement not approved");
        if (approved && segment() == DryRoute.Segment.MEASURE) {
            measuredTicks = 0;
            mm = 0;
        }
        super.start();
    }

    @Override
    void result() {
        if (cross.state != VisionCross.State.COMPLETE) return;
        if (segment() == DryRoute.Segment.MEASURE) {
            measuredTicks = cross.route.motion.position;
            mm = 0;
            fullIndex = 0;
            cross.reason += " ticks=" + measuredTicks + " STOP, measure mm, re-INIT";
        } else if (selection == SEGMENTS.length) {
            fullIndex++;
            if (fullIndex == FULL.length) {
                fullIndex = 0;
                cross.reason += " FULL complete";
            } else cross.reason += " STOP, place for " + FULL[fullIndex] + ", re-INIT FULL";
        }
    }
}
