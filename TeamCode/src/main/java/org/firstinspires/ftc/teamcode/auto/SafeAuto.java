package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.auto.SafeMission.Mode.*;
import static org.firstinspires.ftc.teamcode.auto.SafeMission.Stage.*;
import static org.firstinspires.ftc.teamcode.config.RobotConfig.Vision.*;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.control.RevImuHeadingSource;
import org.firstinspires.ftc.teamcode.drive.RevMecanumDriveIO;
import org.firstinspires.ftc.teamcode.drive.WheelSpeeds;
import org.firstinspires.ftc.teamcode.mechanisms.shooter.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.vision.*;

@Autonomous(name = "ITOBOT: SAFE AUTO", group = "ITOBOT")
public final class SafeAuto extends OpMode {
    private final SafeMission.Approval approval = new SafeMission.Approval();
    private final VisionCrossTest.FrameMonitor monitor = new VisionCrossTest.FrameMonitor();
    private final VisionCross stream = new VisionCross(0, VisionCross.Frame.CAMERA,
            VisionMount.UNKNOWN, VisionMount.UNKNOWN, 0);
    private SafeMission.Mode mode = DRIVE;
    private int inventory;
    private boolean pressed = true, confirmed, released, armed, spinning, live;
    private long start, report, previousCycle;
    private final MotionPrimitive.Straight rest = new MotionPrimitive.Straight();
    private boolean stationary;
    private AutoSession session;
    private SafeMission mission;
    private RevMecanumDriveIO drive;
    private RevImuHeadingSource imu;
    private DriveSnapshot snapshot;
    private ShooterSubsystem shooter;
    private VisionPortalVisionIO camera;
    private String result = "Not started";

    @Override public void init() {
        session = AutoSession.open(this);
        drive = new RevMecanumDriveIO(hardwareMap);
        imu = new RevImuHeadingSource(hardwareMap);
    }

    private boolean held() {
        return gamepad1.left_bumper && gamepad1.right_bumper && gamepad1.a;
    }

    private boolean cameraLive() {
        return stream.cameraReady(System.nanoTime(), camera.cameraState(), camera.fps(), monitor.lastCapture);
    }

    @Override public void init_loop() {
        int select = (gamepad1.dpad_right ? 1 : 0) - (gamepad1.dpad_left ? 1 : 0);
        int count = (gamepad1.dpad_up ? 1 : 0) - (gamepad1.dpad_down ? 1 : 0);
        boolean input = select != 0 || count != 0 || gamepad1.y || gamepad1.b;
        if (!confirmed && !pressed && !gamepad1.b) {
            if (select != 0) {
                mode = SafeMission.Mode.values()[(mode.ordinal() + select + 3) % 3];
                inventory = 0;
            } else if (mode != DRIVE && count != 0)
                inventory = Math.max(0, Math.min(Mission.MAX_POLLEN, inventory + count));
            else if (gamepad1.y && gamepad1.right_trigger > .8 && veto().isEmpty()) {
                if (mode != DRIVE) {
                    shooter = new ShooterSubsystem(hardwareMap, false);
                    camera = new VisionPortalVisionIO(hardwareMap, CAMERA_NAME, monitor);
                    stream.startCameraWait(System.nanoTime());
                }
                confirmed = true;
            }
        }
        pressed = input;
        if (gamepad1.b) requestOpModeStop();
        live = mode == DRIVE || confirmed && cameraLive();
        telemetry.addData("Left/right mode, up/down verified count", "%s / %d", mode, inventory);
        telemetry.addData("m/tick", CompetitionPathDryRun.measuredScale());
        telemetry.addData("Gate", !veto().isEmpty() ? veto() : !confirmed
                ? "RT+Y confirm placement, FL/RL, clear pivots, preload"
                : live ? "READY" : stream.done() ? stream.reason : "Wait for camera");
        telemetry.addLine(mode == AUTO ? "Release controls. START runs AUTO."
                : "After START release, then hold LB+RB+A. B abort.");
    }

    private String veto() {
        if (!Double.isFinite(CompetitionPathDryRun.measuredScale())) return "MEASURE first";
        return approval.veto(mode, inventory, ShooterSubsystem.approved());
    }

    @Override public void start() {
        start = System.nanoTime();
        mission = new SafeMission(mode, approval, inventory, ShooterSubsystem.approved(),
                CompetitionPathDryRun.measuredScale(), start);
        session.offer("mode=" + mode + " scale=" + mission.route.scale + " inventory=" + inventory
                + " parkMs=" + approval.c.parkMs + " confirmed=" + confirmed);
        if (!confirmed || !live || mission.done() || gamepad1.b
                || mode == AUTO && (gamepad1.left_bumper || gamepad1.right_bumper || gamepad1.a
                || gamepad1.y || gamepad1.right_trigger > .1)) {
            finish(mission.done() ? mission.reason : "Unconfirmed or controls held");
            return;
        }
        snapshot = new DriveSnapshot(hardwareMap, 3);
        armed = mode == AUTO;
    }

    @Override public void loop() {
        if (mission == null || mission.done()) return;
        try {
            cycle();
        } catch (RuntimeException e) {
            finish(e.toString());
            throw e;
        }
    }

    private boolean cancelled() {
        return gamepad1.b || armed && mode != AUTO && !held();
    }

    private void cycle() {
        long cycle = System.nanoTime();
        if (cancelled() || session.failure != null || mission.elapsed(cycle) >= SafeMission.BUDGET
                || armed && previousCycle != 0 && cycle - previousCycle >= 100_000_000L) {
            finish(cancelled() ? "Operator abort" : session.failure != null ? session.failure : "Deadline/loop gap");
            return;
        }
        previousCycle = cycle;
        if (!armed) {
            if (!gamepad1.left_bumper && !gamepad1.right_bumper && !gamepad1.a) released = true;
            telemetry.addLine("Release, then hold LB+RB+A. B abort.");
            if (!released || !held()) return;
            armed = true;
        }
        int[] ticks = snapshot.read(drive);
        double yaw = imu.checkedHeadingRadians(System.nanoTime());
        if (!drive.autonomousChannelsReady() || !Double.isFinite(yaw)) {
            finish("Drive channel or IMU");
            return;
        }
        if (!stationary) {
            rest.step(System.nanoTime(), ticks, yaw, 0);
            if (rest.done) { finish(rest.state); return; }
            stationary = rest.ready;
            if (!stationary) return;
        }
        boolean aiming = mission.stage == AIM;
        TargetObservation raw = TargetObservation.NONE;
        if (camera != null && live && (aiming || mission.stage == P1 || mission.stage == REAR_TURN)) {
            live = cameraLive();
            if (!live) session.offer(stream.reason);
            else if (aiming) raw = camera.getScorableTarget("RED", System.nanoTime());
        }
        if (aiming && !live && mode == ACCEPT) { finish(stream.reason); return; }
        if (aiming && live && !spinning && (mode == ACCEPT
                || mission.scoringLeft(System.nanoTime()) > approval.c.pulseMs + 100)) {
            shooter.start();
            spinning = true;
        }
        if (spinning) shooter.update();
        long now = System.nanoTime();
        mission.step(now, ticks, yaw, raw, spinning && shooter.gate.ready,
                spinning ? shooter.gate.fault : "");
        if (mission.stage == AIM && !live) mission.skipScoring(stream.reason);
        if (mission.done()) { finish(null); return; }
        if (mission.departureMs == mission.elapsed(now)) {
            double h = mission.route.heading;
            session.offer("pivotRad FF/FR/RF/RR=" + SafeMission.rotation(h, false, false)
                    + "/" + SafeMission.rotation(h, false, true) + "/" + SafeMission.rotation(h, true, false)
                    + "/" + SafeMission.rotation(h, true, true) + " rehearsalPlan=forward/forward");
        }
        if (spinning && mission.stage != AIM) {
            shooter.stop();
            spinning = false;
        }
        long commit = System.nanoTime();
        if (cancelled() || commit - cycle >= 100_000_000L
                || mission.elapsed(commit) >= SafeMission.BUDGET) {
            finish("Operator abort or stale command");
            return;
        }
        if (mission.feed || aiming && mission.output != WheelSpeeds.STOP) {
            if (!raw.isFresh(commit, MAX_TARGET_AGE_NANOS) || mission.scoringLeft(commit) <= 0) {
                mission.skipScoring("Stale scoring command");
                shooter.stop();
                spinning = false;
                if (mission.done()) { finish(null); return; }
            }
        }
        if (spinning && !shooter.feed(mission.feed) && mission.feed) {
            finish("Feeder interlock " + shooter.gate.fault);
            return;
        }
        long beforeDrive = System.nanoTime();
        if (cancelled() || beforeDrive - cycle >= 100_000_000L
                || mission.elapsed(beforeDrive) >= SafeMission.BUDGET) {
            finish("Late drive commit or cancelled");
            return;
        }
        drive.setAutonomousWheelSpeeds(mission.output);
        if (drive.forwardLimited() || drive.forwardUnobserved()) {
            finish("Front obstacle or sensor unavailable");
            return;
        }
        DryRoute r = mission.route;
        TargetObservation t = mission.vision.corrected;
        session.sample(mission.stage.name(), now, ticks, yaw, imu.yawRateRadiansPerSecond(),
                mission.output, mission.output, "poseM=" + r.x + "," + r.y + "," + r.heading
                + " elapsedMs=" + mission.elapsed(now) + " errorM=" + r.error + " target=" + t.identity
                + " corrected=" + t.rangeMeters + "," + t.bearingRadians + " ageNs=" + (now - t.timestampNanos)
                + " ready=" + (spinning && shooter.gate.ready) + " feed=" + mission.feed
                + " attempts=" + mission.attempts + " reason=" + mission.reason);
        if (now - report >= 200_000_000L) {
            report = now;
            telemetry.addData("Stage / ms", "%s / %d", mission.stage, mission.elapsed(now));
            telemetry.addData("Pose in, deg", "%.2f %.2f %.2f", r.x / Route.IN, r.y / Route.IN,
                    Math.toDegrees(r.heading));
            telemetry.addData("Attempts / pulses", "%d / %d", mission.attempts, mission.pulses);
            if (spinning) shooter.show(telemetry);
        }
    }

    private void halt() {
        try { if (drive != null) drive.stop(); }
        finally { if (shooter != null) shooter.stop(); }
    }

    private void finish(String fault) {
        if (fault != null) mission.abort(fault);
        halt();
        DryRoute r = mission.route;
        result = mode + " " + mission.stage + " scoring=" + mission.scoring
                + " attempts=" + mission.attempts + " pulses=" + mission.pulses
                + " elapsedMs=" + mission.elapsed(System.nanoTime()) + " departureMs=" + mission.departureMs
                + " poseM=" + r.x + "," + r.y + "," + r.heading + " reason=" + mission.reason;
        telemetry.addLine(result);
        telemetry.update();
        requestOpModeStop();
    }

    @Override public void stop() {
        try { halt(); }
        finally {
            if (session != null) session.finish("END " + (mission != null && !mission.done()
                    ? mode + " ABORT STOP attempts=" + mission.attempts : result));
            try { if (snapshot != null) snapshot.close(); }
            finally { if (camera != null) camera.close(); }
        }
    }
}
