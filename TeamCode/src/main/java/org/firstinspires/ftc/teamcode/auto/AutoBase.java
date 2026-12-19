package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.auto.Mission.Mode.*;
import static org.firstinspires.ftc.teamcode.auto.Mission.Stage.*;
import static org.firstinspires.ftc.teamcode.config.RobotConfig.*;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.control.RevImuHeadingSource;
import org.firstinspires.ftc.teamcode.drive.RevMecanumDriveIO;
import org.firstinspires.ftc.teamcode.mechanisms.intake.*;
import org.firstinspires.ftc.teamcode.mechanisms.lift.DualServoLift;
import org.firstinspires.ftc.teamcode.mechanisms.shooter.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.vision.*;

abstract class AutoBase extends OpMode {
    private final Calibration c = new Calibration();
    private final Mission m;
    private final boolean scoring, flower;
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
    private long start, lastReport;
    private boolean enabled;

    AutoBase(Mission.Mode mode) {
        m = new Mission(c, mode);
        scoring = mode == COMPETITION || mode == PRELOAD;
        flower = mode == COMPETITION || mode == FLOWER;
    }

    public void init() {
        session = AutoSession.open(this);
        boolean liftApproved =
                Lift.COMPETITION_ENABLED
                        && Lift.ASSEMBLED_TRAVEL_VERIFIED
                        && !Lift.DISCONNECTED_BENCH_TEST;
        enabled = c.mayArm(m.mode, ShooterSubsystem.approved(), liftApproved, Intake.ENABLED);
        telemetry.addData("RED only", m.mode == PRELOAD ? "Stationary" : c.layout);
        telemetry.addData(
                "Safety gate",
                enabled ? "Approved configuration" : "LOCKED - see Calibration / RobotConfig");
        if (flower) telemetry.addLine("LOCKED: FLOWER lateral route requires redesign");
        session.offer("mode=" + m.mode + " enabled=" + enabled + " layout=" + c.layout);
        if (!enabled) {
            m.abort("Not validated");
            return;
        }
        drive = new RevMecanumDriveIO(hardwareMap);
        imu = new RevImuHeadingSource(hardwareMap);
        if (m.mode != PATH)
            intake =
                    new IntakeSubsystem(
                            new RevIntakeIO(hardwareMap),
                            Intake.INTAKE_POWER,
                            Intake.OUTTAKE_POWER,
                            Intake.TRIGGER_DEADBAND);
        shooter = new ShooterSubsystem(hardwareMap, !scoring);
        if (flower) {
            lift = new DualServoLift(hardwareMap);
            lift.confirmHardware();
            lift.checkPwm();
            if (!lift.fault().isEmpty()) throw new IllegalStateException(lift.fault());
        }
        if (scoring) {
            camera = new VisionPortalVisionIO(hardwareMap);
            lock = new ShotLock(c);
        }
        nav = new Navigation(c, m.mode);
    }

    private void sense() {
        yaw = imu.checkedHeadingRadians(System.nanoTime());
        ticks = nav.odom == null ? null : drive.positions(nav.odom.layout.count);
        nav.sample(System.nanoTime(), yaw, ticks);
    }

    public void start() {
        if (!enabled) {
            requestOpModeStop();
            return;
        }
        try {
            start = System.nanoTime();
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
            if (scoring) shooter.start();
            if (!shooter.gate.fault.isEmpty()) {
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
        shooter.feed(false);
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
        if (commandLift(m.stage, lift)) {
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

    private void active() {
        if (expired()) {
            finish("Deadline");
            return;
        }
        sense();
        if (!nav.fault.isEmpty()) {
            finish(nav.fault);
            return;
        }
        if (lift != null) {
            lift.checkPwm();
            if (!lift.fault().isEmpty()) {
                finish(lift.fault());
                return;
            }
        }
        shooter.update();
        if (!shooter.gate.fault.isEmpty()) {
            finish(shooter.gate.fault);
            return;
        }
        boolean aiming = m.stage.owner == Mission.Owner.VISION_ALIGNMENT;
        target =
                aiming
                        ? camera.getScorableTarget("RED", System.nanoTime())
                        : TargetObservation.NONE;
        boolean still =
                nav.still()
                        && (!aiming || m.mode != PRELOAD || drive.wheelsStopped(c.layout.count));
        long now = System.nanoTime(), ms = (now - start) / 1000000;
        boolean aligned = aiming && lock.update(target, now, still);
        boolean wasFeeding = m.feed;
        boolean arrived =
                nav.compute(m.stage, ms - m.entered, aiming ? lock.turn : 0, m.mode == PRELOAD);
        m.tick(ms, arrived, aligned, shooter.gate.ready, nav.fault);
        if (m.stage == DONE) {
            finish(m.reason);
            return;
        }
        if (expired()) {
            finish("Deadline");
            return;
        }
        if (m.entry) transition();
        if (m.stage == DONE) return;
        if (m.feed && !target.isFresh(System.nanoTime(), Vision.MAX_TARGET_AGE_NANOS))
            m.interruptFeed(ms);
        if (wasFeeding && !m.feed) lock.reset();
        if (!shooter.feed(m.feed) && m.feed) m.interruptFeed(ms);
        if (intake != null) intake.update(m.intake() ? 1 : 0, 0);
        if (expired()) {
            finish("Deadline");
            return;
        }
        if (!m.entry) {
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
        String detail = "progress=" + nav.progress;
        if (aiming) {
            TargetObservation corrected = VisionMount.previousCamera(target);
            detail += " id=" + target.identity + " ageNs=" + (now - target.timestampNanos)
                    + " raw=" + target.rangeMeters + "," + target.bearingRadians
                    + " corrected=" + corrected.rangeMeters + "," + corrected.bearingRadians
                    + " fps=" + camera.fps();
        }
        session.sample(m.stage + "/" + m.stage.owner, now, ticks, yaw, imu.yawRateRadiansPerSecond(),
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
            if (camera != null) camera.close();
        }
    }
}
