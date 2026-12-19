package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.geometry.*;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.*;

import org.firstinspires.ftc.teamcode.control.RevImuHeadingSource;
import org.firstinspires.ftc.teamcode.drive.*;
import org.firstinspires.ftc.teamcode.localization.Pose2d;

@Autonomous(name = "ITOBOT: Navigation Path Test", group = "Diagnostics")
public final class PathTest extends OpMode {
    enum TestCase {
        FORWARD,
        REVERSE,
        TURN_90,
        TURN_180,
        CURVE,
        REVERSE_CURVE,
        S_CURVE,
        MULTI,
        FINAL_HEADING
    }

    private final Calibration c = new Calibration();
    private TestCase selected = TestCase.FORWARD;
    private boolean held;
    private RevMecanumDriveIO drive;
    private RevImuHeadingSource imu;
    private Trial trial;
    private DriveSnapshot snapshot;
    private AutoSession session;
    private long report;
    private int samples;
    private double peakMs;

    public void init() {
        session = AutoSession.open(this);
        drive = new RevMecanumDriveIO(hardwareMap);
        imu = new RevImuHeadingSource(hardwareMap);
        display();
    }

    private void display() {
        telemetry.addData("D-pad left/right in INIT", selected);
        telemetry.addData("Origin", "0,0 facing +Y / " + c.layout);
        telemetry.addData("Calibration", c.pathReady() ? "Ready" : "LOCKED");
    }

    public void init_loop() {
        boolean l = gamepad1.dpad_left, r = gamepad1.dpad_right;
        TestCase[] all = TestCase.values();
        if (!held && l != r)
            selected = all[(selected.ordinal() + (r ? 1 : all.length - 1)) % all.length];
        held = l || r;
        display();
    }

    public void start() {
        trial = new Trial(c, selected, System.nanoTime());
        if (trial.finished) finish();
        else snapshot = new DriveSnapshot(hardwareMap, trial.pose.layout.count);
    }

    public void loop() {
        if (trial == null || trial.finished) return;
        try {
            if (gamepad1.b) {
                trial.end("Operator abort");
                finish();
                return;
            }
            double yaw = imu.checkedHeadingRadians(System.nanoTime());
            int[] ticks = snapshot.read(drive);
            long now = System.nanoTime();
            trial.tick(now, yaw, ticks);
            samples++;
            peakMs = Math.max(peakMs, trial.pose.dt * 1000);
            if (trial.finished) {
                finish();
                return;
            }
            if (trial.expired(System.nanoTime())) {
                trial.end("Deadline");
                finish();
                return;
            }
            drive.setAutonomousWheelSpeeds(trial.output);
            if (drive.forwardLimited() || drive.forwardUnobserved()) {
                trial.end("Front guard");
                finish();
                return;
            }
            session.sample(selected + "/" + trial.leg, now, ticks, yaw, trial.pose.omega, trial.output,
                    trial.output, "progress=" + (trial.tracker == null ? 0 : trial.tracker.progress));
            if (now - report >= 200000000L) {
                status();
                report = now;
                samples = 0;
                peakMs = 0;
            }
        } catch (RuntimeException e) {
            trial.end(e.toString());
            stop();
            throw e;
        }
    }

    private void status() {
        telemetry.addData("Test / leg / result", "%s %d %s", selected, trial.leg + 1, trial.reason);
        long elapsedNs = System.nanoTime() - (report == 0 ? trial.start : report);
        if (elapsedNs > 0 && samples > 0)
            telemetry.addData("Window Hz / max ms", "%.1f %.2f", samples * 1e9 / elapsedNs, peakMs);
        EncoderPose p = trial.pose;
        telemetry.addData("Layout / valid / loop ms", "%s %b %.2f", p.layout, p.valid, p.dt * 1000);
        if (p.valid) {
            telemetry.addData(
                    "X Y m / heading deg",
                    "%.3f %.3f %.1f",
                    p.getPose().xMeters,
                    p.getPose().yMeters,
                    Math.toDegrees(p.getPose().headingRadians));
            telemetry.addData("v m/s / yaw rad/s", "%.3f %.3f", p.forwardMps, p.omega);
            telemetry.addData(
                    "FL-RL m/s / yaw residual / coast",
                    "%.3f %.3f %b",
                    p.pairMps,
                    p.yawResidual,
                    p.unexpected);
        }
        PathTracker t = trial.tracker;
        if (t != null) {
            telemetry.addData(
                    "Progress / lookahead m", "%.3f %.3f %.3f", t.progress, t.targetX, t.targetY);
            telemetry.addData(
                    "Cross-track m / heading error deg",
                    "%.3f %.2f",
                    t.crossTrack,
                    Math.toDegrees(t.headingError));
        }
        telemetry.addData(
                "Left / right", "%.3f %.3f", trial.output.frontLeft, trial.output.frontRight);
        telemetry.update();
    }

    private void finish() {
        stop();
        status();
        requestOpModeStop();
    }

    public void stop() {
        if (trial != null && !trial.finished) trial.end("STOP");
        try {
            if (drive != null) drive.stop();
        } finally {
            if (session != null) session.finish("END " + (trial == null ? "FTC STOP" : trial.reason));
            if (snapshot != null) snapshot.close();
        }
    }

    static final class Trial {
        final EncoderPose pose;
        final Calibration c;
        final TestCase test;
        final long start;
        long legStart;
        int leg;
        boolean finished;
        String reason = "Running";
        PathTracker tracker;
        WheelSpeeds output = WheelSpeeds.STOP;

        Trial(Calibration c, TestCase test, long ns) {
            this.c = c;
            this.test = test;
            start = legStart = ns;
            pose = new EncoderPose(new Pose2d(0, 0, Math.PI / 2), c);
            if (!c.pathReady()) end("Calibration locked");
        }

        boolean expired(long ns) {
            return ns < start
                    || ns - start >= c.deadline * 1000000L
                    || ns - legStart >= 12000000000L;
        }

        void end(String why) {
            reason = why;
            finished = true;
            output = WheelSpeeds.STOP;
            if (tracker != null && !tracker.done) tracker.abort(why);
        }

        void tick(long ns, double yaw, int[] ticks) {
            if (finished) return;
            if (expired(ns)) {
                end("Deadline");
                return;
            }
            pose.sample(ns, ticks, yaw, output);
            if (!pose.valid) {
                end(pose.fault);
                return;
            }
            if (tracker == null) {
                tracker = build(ns);
                return;
            }
            tracker.update(ns, pose);
            if (!tracker.fault.isEmpty()) {
                end(tracker.fault);
                return;
            }
            output = tracker.output;
            if (tracker.done) {
                if (test == TestCase.MULTI && leg == 0) {
                    leg++;
                    legStart = ns;
                    tracker = build(ns);
                } else end("Settled");
            }
        }

        // Local test geometry in metres. Pedro consumes inches.
        private static Pose point(double x, double y) {
            return new Pose(x / Route.IN, y / Route.IN);
        }

        private PathTracker build(long ns) {
            Pose2d p = pose.getPose();
            Pose from = point(p.xMeters, p.yMeters);
            double h = Math.PI / 2;
            boolean reverse = false;
            Path path = null;
            switch (test) {
                case TURN_90:
                    h = Math.PI;
                    break;
                case TURN_180:
                    h = -Math.PI / 2;
                    break;
                case CURVE:
                case REVERSE_CURVE:
                    reverse = test == TestCase.REVERSE_CURVE;
                    int sign = reverse ? -1 : 1;
                    path =
                            new Path(
                                    new BezierCurve(
                                            from,
                                            point(0, .6 * sign),
                                            point(.6 * sign, .6 * sign)));
                    h = 0;
                    break;
                case S_CURVE:
                    path =
                            new Path(
                                    new BezierCurve(
                                            from, point(0, .5), point(.5, .5), point(.5, 1)));
                    break;
                case MULTI:
                    if (leg == 0) path = new Path(new BezierLine(from, point(0, .6)));
                    else {
                        path = new Path(new BezierCurve(from, point(0, 1.1), point(.5, 1.1)));
                        h = 0;
                    }
                    break;
                case REVERSE:
                    reverse = true;
                    path = new Path(new BezierLine(from, point(0, -1)));
                    break;
                case FINAL_HEADING:
                    h = 0;
                    path = new Path(new BezierLine(from, point(0, .6)));
                    break;
                case FORWARD:
                    path = new Path(new BezierLine(from, point(0, 1)));
                    break;
            }
            return new PathTracker(c, path, reverse, h, p, ns);
        }
    }
}
