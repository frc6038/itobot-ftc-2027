package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.auto.Mission.Mode.*;
import static org.firstinspires.ftc.teamcode.auto.Mission.Stage.*;
import static org.firstinspires.ftc.teamcode.config.RobotConfig.*;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.control.RevImuHeadingSource;
import org.firstinspires.ftc.teamcode.drive.RevMecanumDriveIO;
import org.firstinspires.ftc.teamcode.drive.WheelSpeeds;
import org.firstinspires.ftc.vision.VisionPortal.CameraState;
import org.firstinspires.ftc.teamcode.mechanisms.intake.*;
import org.firstinspires.ftc.teamcode.mechanisms.lift.DualServoLift;
import org.firstinspires.ftc.teamcode.mechanisms.shooter.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.vision.*;

abstract class AutoBase extends OpMode {
    private final Calibration c = new Calibration();
    private Mission m;
    private boolean scoring, flower, released, armed, selected;
    private VisionCross stream;
    private VisionCrossTest.FrameMonitor monitor;
    private DriveSnapshot snapshot;
    private Navigation nav;
    private AutoSession session;
    private int[] ticks;
    private double yaw;
    private RevMecanumDriveIO drive;
    private RevImuHeadingSource imu;
    private ShooterSubsystem shooter;
    private IntakeSubsystem intake;
    private DualServoLift lift;
    private VisionPortalVisionIO camera;
    private ShotLock lock;
    private TargetObservation target = TargetObservation.NONE;
    private long start, lastReport, lastCycle, stillSince;
    private boolean enabled;

    AutoBase(Mission.Mode mode) {
        m = new Mission(c, mode);
        scoring = mode == COMPETITION || mode == PRELOAD;
        flower = mode == COMPETITION || mode == FLOWER;
    }

    public void init() {
        session = AutoSession.open(this);
        configure();
    }

    @Override
    public void init_loop() {
        if (m.mode == COMPETITION && !enabled && gamepad1.x && !selected) {
            selected = true;
            m = new Mission(c, REHEARSAL);
            scoring = flower = false;
            configure();
        }
        telemetry.addData("Mode / gate", "%s %s", m.mode, enabled ? "Approved" : "LOCKED");
        if (m.mode == COMPETITION && !enabled) telemetry.addLine("X select drive-only rehearsal");
        if (m.mode == REHEARSAL && enabled) telemetry.addLine("After START release then hold LB+RB+A. B stop.");
    }

    private void configure() {
        boolean liftApproved =
                Lift.COMPETITION_ENABLED
                        && Lift.ASSEMBLED_TRAVEL_VERIFIED
                        && !Lift.DISCONNECTED_BENCH_TEST;
        enabled = c.mayArm(m.mode, ShooterSubsystem.approved(), liftApproved, Intake.ENABLED);
        telemetry.addData("RED only", m.mode == PRELOAD ? "Stationary" : c.layout);
        telemetry.addData(
                "Safety gate",
                enabled ? "Approved configuration" : "LOCKED - see Calibration / RobotConfig");
        if (flower && !enabled) telemetry.addLine("Mechanisms vetoed");
        session.offer("mode=" + m.mode + " enabled=" + enabled + " layout=" + c.layout);
        if (!enabled) {
            m.abort("Not validated");
            return;
        }
        drive = new RevMecanumDriveIO(hardwareMap);
        imu = new RevImuHeadingSource(hardwareMap);
        if (m.mode != PATH && m.mode != REHEARSAL)
            intake =
                    new IntakeSubsystem(
                            new RevIntakeIO(hardwareMap),
                            Intake.INTAKE_POWER,
                            Intake.OUTTAKE_POWER,
                            Intake.TRIGGER_DEADBAND);
        if (scoring) shooter = new ShooterSubsystem(hardwareMap, false);
        if (flower) {
            lift = new DualServoLift(hardwareMap);
            lift.confirmHardware();
            lift.checkPwm();
            if (!lift.fault().isEmpty()) throw new IllegalStateException(lift.fault());
        }
        if (m.mode == REHEARSAL || m.mode == COMPETITION) {
            monitor = new VisionCrossTest.FrameMonitor();
            stream = new VisionCross(0, VisionCross.Frame.CAMERA, VisionMount.UNKNOWN, VisionMount.UNKNOWN, 0);
        }
        if (scoring || stream != null) {
            camera = new VisionPortalVisionIO(hardwareMap, Vision.CAMERA_NAME, monitor);
            lock = new ShotLock(c);
        }
        nav = new Navigation(c, m.mode);
    }

    private void sense() {
        yaw = imu.checkedHeadingRadians(System.nanoTime());
        ticks = nav.odom == null ? null : snapshot.read(drive);
        nav.sample(System.nanoTime(), yaw, ticks);
    }

    public void start() {
        if (!enabled) {
            requestOpModeStop();
            return;
        }
        try {
            start = System.nanoTime();
            if (nav.odom != null) snapshot = new DriveSnapshot(hardwareMap, nav.odom.layout.count);
            if (stream != null) stream.startCameraWait(start);
            sense();
            if (lift != null) lift.startDirect(false, false);
            if (!nav.fault.isEmpty()) {
                finish(nav.fault);
                return;
            }
            m.start();
            if (m.stage == DONE || expired()) {
                finish(m.stage == DONE ? m.reason : "Deadline");
                return;
            }
            if (stream != null) return; // Wait at zero before initializing the first tracker.
            if (scoring) shooter.start();
            if (scoring && !shooter.gate.fault.isEmpty()) {
                finish(shooter.gate.fault);
                return;
            }
            transition();
        } catch (RuntimeException e) {
            finish(e.toString());
            throw e;
        }
    }

    private boolean expired() {
        return System.nanoTime() - start >= c.deadline * 1000000L;
    }

    private void transition() {
        drive.stop();
        if (scoring) shooter.feed(false);
        if (intake != null && !m.intake()) intake.stop();
        if (lock != null) lock.reset();
        nav.enter(m.stage);
        if (!nav.fault.isEmpty()) {
            finish(nav.fault);
            return;
        }
        if (expired()) {
            finish("Deadline");
            return;
        }
        if (lift != null && commandLift(m.stage, lift)) {
            if (!lift.fault().isEmpty()) {
                finish(lift.fault());
                return;
            }
            m.entered = (System.nanoTime() - start) / 1000000;
        }
    }

    // Direct inputs are X (UP), Y (DOWN). Retain DOWN throughout collection and reverse exit.
    static boolean commandLift(Mission.Stage stage, DualServoLift lift) {
        if (stage != DEPLOY && stage != RETRACT) return false;
        lift.updateDirect(stage == RETRACT, stage == DEPLOY);
        return true;
    }

    public void loop() {
        if (!enabled || m.stage == DONE) return;
        try {
            active();
        } catch (RuntimeException e) {
            finish(e.toString());
            throw e;
        }
    }

    private boolean held() {
        return gamepad1.left_bumper && gamepad1.right_bumper && gamepad1.a;
    }

    private boolean cameraReady() {
        CameraState state = camera.cameraState();
        double fps = camera.fps();
        long capture = monitor.lastCapture;
        boolean ready = stream.cameraReady(System.nanoTime(), state, fps, capture);
        if (!ready && stream.done()) finish(stream.reason);
        return ready;
    }

    private void active() {
        long cycle = System.nanoTime();
        if (stream != null && armed && cycle - lastCycle > 100_000_000L) {
            finish("Stale control loop");
            return;
        }
        lastCycle = cycle;
        if (stream != null && session.failure != null) {
            finish("Session failure " + session.failure);
            return;
        }
        if (stream != null && (gamepad1.b || armed && !held())) {
            finish("Operator abort");
            return;
        }
        if (expired()) {
            finish("Deadline");
            return;
        }
        boolean aiming = m.stage.owner == Mission.Owner.VISION_ALIGNMENT;
        target =
                aiming
                        ? camera.getScorableTarget("RED", System.nanoTime())
                        : TargetObservation.NONE;
        sense();
        if (!nav.fault.isEmpty()) {
            finish(nav.fault);
            return;
        }
        if (stream != null) {
            boolean live = cameraReady();
            if (m.stage == DONE) return;
            if (!armed) {
                session.sample(live ? "READY" : "CAMERA_WAIT", cycle, ticks, yaw,
                        imu.yawRateRadiansPerSecond(), WheelSpeeds.STOP, WheelSpeeds.STOP,
                        "sdk=" + camera.cameraState() + " fps=" + camera.fps());
                if (!live) return;
                if (!nav.still()) {
                    released = false;
                    stillSince = 0;
                } else if (stillSince == 0) stillSince = cycle;
                else if (cycle - stillSince >= 250_000_000L
                        && !gamepad1.left_bumper && !gamepad1.right_bumper && !gamepad1.a)
                    released = true;
                telemetry.addLine("Release controls, then hold LB+RB+A. B stop.");
                if (!released || !held() || !nav.still()) return;
                armed = true;
                if (scoring) shooter.start();
                transition();
                m.entered = (System.nanoTime() - start) / 1000000;
                return;
            }
        }
        if (lift != null) {
            lift.checkPwm();
            if (!lift.fault().isEmpty()) {
                finish(lift.fault());
                return;
            }
        }
        if (scoring) shooter.update();
        if (scoring && !shooter.gate.fault.isEmpty()) {
            finish(shooter.gate.fault);
            return;
        }
        boolean still =
                nav.still()
                        && (!aiming || m.mode != PRELOAD || drive.wheelsStopped(c.layout.count));
        long now = System.nanoTime(), ms = (now - start) / 1000000;
        boolean wasFeeding = m.feed;
        boolean aligned, arrived;
        if (aiming && stream != null) {
            aligned = nav.aim(target, lock, now);
            arrived = false;
        } else {
            aligned = aiming && lock.update(target, now, still);
            arrived = nav.compute(m.stage, ms - m.entered, aiming ? lock.turn : 0, m.mode == PRELOAD);
        }
        m.tick(ms, arrived, aligned, scoring && shooter.gate.ready, nav.fault);
        if (m.stage == DONE) {
            finish(m.reason);
            return;
        }
        if (expired()) {
            finish("Deadline");
            return;
        }
        if (stream != null) {
            if (!cameraReady()) return;
            if (System.nanoTime() - cycle >= 100_000_000L) {
                finish("Stale control cycle");
                return;
            }
            if (!held() || gamepad1.b) {
                finish("Operator abort");
                return;
            }
            if (aiming && nav.output != WheelSpeeds.STOP
                    && !target.isFresh(System.nanoTime(), Vision.MAX_TARGET_AGE_NANOS)) {
                finish("Stale alignment command");
                return;
            }
        }
        if (m.entry) transition();
        if (m.stage == DONE) return;
        if (m.feed && !target.isFresh(System.nanoTime(), Vision.MAX_TARGET_AGE_NANOS))
            m.interruptFeed(ms);
        if (wasFeeding && !m.feed) lock.reset();
        if (scoring && !shooter.feed(m.feed) && m.feed) {
            m.interruptFeed(ms);
            lock.reset();
        }
        if (intake != null) intake.update(m.intake() ? 1 : 0, 0);
        if (expired()) {
            finish("Deadline");
            return;
        }
        if (!m.entry) {
            if (stream != null && (!held() || gamepad1.b)) {
                finish("Operator abort");
                return;
            }
            drive.setAutonomousWheelSpeeds(nav.output);
            if (drive.forwardLimited() || drive.forwardUnobserved()) {
                finish(drive.forwardLimited() ? "Forward obstacle" : "Front ToF unavailable");
                return;
            }
        }
        if (expired()) {
            finish("Deadline");
            return;
        }
        String detail = "progress=" + nav.progress + " poseIn=" + nav.actual
                + " feed=" + m.feed + " attempts=" + m.attempts + " intake=" + m.intake()
                + " shooterReady=" + (scoring && shooter.gate.ready)
                + " remainingMs=" + m.remaining();
        if (camera != null) detail += " fps=" + camera.fps() + " sdk=" + camera.cameraState();
        if (aiming) {
            TargetObservation corrected = stream == null ? VisionMount.previousCamera(target) : nav.corrected;
            detail += " id=" + target.identity + " ageNs=" + (now - target.timestampNanos)
                    + " raw=" + target.rangeMeters + "," + target.bearingRadians
                    + " corrected=" + corrected.rangeMeters + "," + corrected.bearingRadians
                    + " coverage=" + target.coveragePercent;
        }
        session.sample(m.stage + "/" + nav.controller(), now, ticks, yaw, imu.yawRateRadiansPerSecond(),
                nav.output, nav.output, detail);
        if (now - lastReport >= 200000000L) {
            lastReport = now;
            report(now);
        }
    }

    private void report(long now) {
        telemetry.addData("RED", m.mode == PRELOAD ? "Stationary" : c.layout);
        telemetry.addData(
                "Stage / path / owner", "%s / %d / %s", m.stage, m.stage.path, m.stage.owner);
        telemetry.addData(
                "Elapsed / left / stage limit ms",
                "%d / %d / %d",
                m.elapsed,
                m.remaining(),
                m.stage.limit);
        if (nav.odom != null) telemetry.addData("Path progress", nav.progress);
        telemetry.addData("Pose in", nav.actual == null ? "XY unavailable" : nav.actual.toString());
        telemetry.addData(
                "Localization / heading deg",
                "%s / %.1f",
                nav.fault.isEmpty() ? "OK" : nav.fault,
                Math.toDegrees(nav.heading));
        telemetry.addData(
                "Target / ms / m / deg",
                "%s %.0f %.2f %.1f",
                target.identity,
                (now - target.timestampNanos) / 1e6,
                target.rangeMeters,
                Math.toDegrees(target.bearingRadians));
        telemetry.addData(
                "Lift command", lift == null ? "unused" : lift.command(0) + "/" + lift.command(1));
        if (intake != null) telemetry.addData("Intake", intake.getCommandedPower());
        telemetry.addData(
                "Inventory", m.inventoryUnknown || !scoring ? "Unknown" : "4 assumed at start");
        if (scoring)
            telemetry.addData(
                    "Window attempts / total interrupted", "%d / %d", m.attempts, m.interrupted);
        telemetry.addData("Abort", m.reason);
        if (scoring) shooter.show(telemetry);
        telemetry.update();
    }

    private void finish(String reason) {
        m.abort(reason);
        m.elapsed = (System.nanoTime() - start) / 1000000;
        halt();
        report(System.nanoTime());
        requestOpModeStop();
    }

    private void halt() {
        try {
            if (drive != null) drive.stop();
        } finally {
            try {
                if (shooter != null) shooter.stop();
            } finally {
                try {
                    if (intake != null) intake.stop();
                } finally {
                    if (nav != null) nav.release();
                }
            }
        }
    }

    public void stop() {
        if (m.stage != DONE) m.abort("STOP");
        try {
            halt();
        } finally {
            if (session != null) session.finish("END " + m.stage + " reason=" + m.reason);
            try {
                if (snapshot != null) snapshot.close();
            } finally {
                if (camera != null) camera.close();
            }
        }
    }
}
