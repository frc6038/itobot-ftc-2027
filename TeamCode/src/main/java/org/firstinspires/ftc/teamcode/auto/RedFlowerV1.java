package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.auto.FlowerCycle.Phase.*;
import static org.firstinspires.ftc.teamcode.auto.FlowerCycle.MS;
import static org.firstinspires.ftc.teamcode.math.AngleMath.normalizeRadians;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import java.util.Arrays;
import org.firstinspires.ftc.teamcode.config.RobotConfig.Drive;
import org.firstinspires.ftc.teamcode.config.RobotConfig.Intake;
import org.firstinspires.ftc.teamcode.control.RevImuHeadingSource;
import org.firstinspires.ftc.teamcode.drive.RevMecanumDriveIO;
import org.firstinspires.ftc.teamcode.drive.WheelSpeeds;
import org.firstinspires.ftc.teamcode.mechanisms.intake.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.mechanisms.intake.RevIntakeIO;
import org.firstinspires.ftc.teamcode.mechanisms.lift.DualServoLift;
import org.firstinspires.ftc.teamcode.mechanisms.shooter.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.vision.TargetObservation;
import org.firstinspires.ftc.teamcode.vision.VisionPortalVisionIO;

@Autonomous(name = "ITOBOT: RED FLOWER V1", group = "Experimental")
public final class RedFlowerV1 extends OpMode {
    private final FlowerCycle.Acceptance checks = new FlowerCycle.Acceptance();
    private RevMecanumDriveIO drive;
    private DriveSnapshot snapshot;
    private DcMotorEx[] motors;
    private RevImuHeadingSource imu;
    private RevIntakeIO intakeIO;
    private IntakeSubsystem intake;
    private ShooterSubsystem shooter;
    private DualServoLift lift;
    private AutoSession session;
    private RedDirectShoot.Run first;
    private FlowerCycle cycle;
    private long start;
    private boolean terminal;
    private volatile VisionPortalVisionIO camera;
    private volatile String cameraStatus = "opening";
    private boolean closed;
    private int[] prior;
    private final int[] delta = new int[3];
    private String liftCommand = "unchanged";

    @Override public void init() {
        try {
            session = AutoSession.open(this);
            drive = new RevMecanumDriveIO(hardwareMap);
            motors = new DcMotorEx[]{
                hardwareMap.get(DcMotorEx.class, Drive.FRONT_LEFT_NAME),
                hardwareMap.get(DcMotorEx.class, Drive.FRONT_RIGHT_NAME),
                hardwareMap.get(DcMotorEx.class, Drive.REAR_LEFT_NAME),
                hardwareMap.get(DcMotorEx.class, Drive.REAR_RIGHT_NAME)
            };
            imu = new RevImuHeadingSource(hardwareMap);
            snapshot = new DriveSnapshot(hardwareMap, 3);
            intakeIO = new RevIntakeIO(hardwareMap);
            intake = new IntakeSubsystem(intakeIO, Intake.INTAKE_POWER, Intake.OUTTAKE_POWER, Intake.TRIGGER_DEADBAND);
            shooter = new ShooterSubsystem(hardwareMap, false);
            if (checks.block().isEmpty()) {
                lift = new DualServoLift(hardwareMap);
                lift.confirmHardware();
            }
            telemetry.addLine("FIRES AT START / rear RED AUDIENCE / 270 deg");
            telemetry.addLine(lift == null ? "FIRST SHOT ONLY: " + checks.block() : "EXPERIMENTAL FLOWER");
            new Thread(this::openCamera, "Flower-camera").start();
        } catch (RuntimeException e) {
            finish("Init fault " + e);
        }
    }

    private void openCamera() {
        try {
            VisionPortalVisionIO opened = new VisionPortalVisionIO(hardwareMap);
            synchronized (this) {
                if (!closed) {
                    camera = opened;
                    cameraStatus = "open";
                    return;
                }
            }
            opened.close();
        } catch (RuntimeException e) { cameraStatus = "unavailable " + e; }
    }

    @Override public void start() {
        if (terminal) return;
        start = System.nanoTime();
        first = new RedDirectShoot.Run(drive, shooter, intake, System::nanoTime);
        if (lift != null) lift.start();
        loop();
    }

    private boolean stopRequested(long now) {
        if (gamepad1.b) finish("Operator abort");
        else if (session.failure != null) finish(session.failure);
        else if (now < start || now-start >= (TimedRoute.DEADLINE_MS-150)*MS) finish("Deadline reserve");
        return terminal;
    }

    @Override public void loop() {
        if (terminal) return;
        try {
            long begin = System.nanoTime();
            if (stopRequested(begin)) return;
            int[] ticks = snapshot.read(drive);
            if (prior == null) prior = ticks.clone();
            for (int i=0; i<3; i++) {
                delta[i] = ticks[i]-prior[i];
                prior[i] = ticks[i];
            }
            double yaw = imu.checkedHeadingRadians(System.nanoTime());
            if (!drive.autonomousChannelsReady() || !intakeIO.channelReady()) {
                finish("Drive/intake disabled or overcurrent");
                return;
            }
            for (DcMotorEx motor : motors)
                if (motor.isOverCurrent()) { finish("Drive overcurrent"); return; }
            TargetObservation raw = TargetObservation.NONE;
            if (cycle != null && cycle.phase == AIM && camera != null) {
                try { raw = camera.getScorableTarget("RED", System.nanoTime()); }
                catch (RuntimeException e) { cameraStatus = "read fault " + e; }
            }
            long now = System.nanoTime();
            if (stopRequested(now)) return;
            if (now-begin >= 100*MS) { finish("Late sample"); return; }
            if (cycle == null) {
                first.step(begin, ticks, yaw, true);
                if (first.route.done()) { finish(first.route.reason); return; }
                // Intercept the transition before the first drive command.
                if (first.route.phase == TimedRoute.Phase.DRIVE_P1)
                    cycle = new FlowerCycle(checks, start, now, ticks, yaw, Math.toRadians(first.route.heading));
            } else {
                lift.checkPwm();
                if (!lift.fault().isEmpty()) { finish(lift.fault()); return; }
                boolean spun = cycle.spinning;
                if (spun) {
                    shooter.update();
                    if (!shooter.gate.fault.isEmpty()) { finish(shooter.gate.fault); return; }
                }
                FlowerCycle.Phase before = cycle.phase;
                now = System.nanoTime();
                if (stopRequested(now)) return;
                if (now-begin >= 100*MS) { finish("Late command"); return; }
                cycle.step(now, ticks, yaw, raw);
                if (!cycle.done()) apply(before, spun);
            }
            if (terminal) return;
            if (cycle != null && cycle.done()) { finish(cycle.phase + " " + cycle.reason); return; }
            log(now, ticks, yaw, raw);
        } catch (RuntimeException e) { finish("Hardware fault " + e); }
    }

    private void apply(FlowerCycle.Phase before, boolean spun) {
        if (stopRequested(System.nanoTime())) return;
        drive.setAutonomousWheelSpeeds(cycle.wheels);
        if (drive.forwardLimited() || drive.forwardUnobserved()) { finish("Drive inhibited"); return; }
        if (before == cycle.phase) return;
        if (cycle.phase == DOWN || cycle.phase == UP) {
            intake.stop();
            lift.updateDirect(cycle.phase == UP, cycle.phase == DOWN);
            if (!lift.fault().isEmpty()) { finish(lift.fault()); return; }
            liftCommand = cycle.phase == UP ? "UP 1.0" : "DOWN 0.0";
        }
        if (cycle.phase == PRIME) intake.update(1, 0);
        if (!spun && cycle.spinning) {
            shooter.startRedDirectShoot();
            if (!shooter.bothCommanded() || !shooter.gate.fault.isEmpty()) {
                finish("Second shooter start " + shooter.gate.fault);
                return;
            }
            cycle.spinAt = System.nanoTime();
        }
        if (cycle.phase == FEED) {
            if (stopRequested(System.nanoTime())) return;
            if (MotionPrimitive.PivotRest.powered(cycle.wheels)
                    || !TimedAuto.applyScoring(TimedRoute.Phase.SPINUP, TimedRoute.Phase.FEED, shooter, intake)) {
                finish("Feed interlock");
                return;
            }
        }
        cycle.since = System.nanoTime(); // settle and feed from the successful write
    }

    private void log(long now, int[] ticks, double yaw, TargetObservation raw) {
        String phase = cycle == null ? "FIRST_" + first.route.phase : cycle.phase + "_" + cycle.leg
                + (cycle.returning ? "_RETURN" : "_OUT");
        long elapsed = (now-start)/MS;
        WheelSpeeds wheels = cycle == null ? WheelSpeeds.STOP : cycle.wheels;
        double heading = cycle == null ? Math.toRadians(first.route.heading) : cycle.heading;
        String details = "elapsedMs=" + elapsed + " leftMs=" + (TimedRoute.DEADLINE_MS-elapsed)
                + " headingDeg=" + Math.toDegrees(heading)
                + " errorDeg=" + Math.toDegrees(normalizeRadians((cycle == null ? FlowerCycle.HOME : cycle.target)-heading))
                + " lift=" + liftCommand + " intake=" + intake.getCommandedPower() + " " + shooter.autoStatus()
                + " deltaFL_FR_RL=" + Arrays.toString(delta) + " camera=" + cameraStatus;
        if (cycle != null) details += " targetIn=" + FlowerCycle.distance(cycle.leg)
                + " actualSignedIn=" + cycle.actual
                + " xy=" + cycle.x + "," + cycle.y + " id=" + raw.identity + " bearingRad=" + cycle.bearing
                + " ageMs=" + (raw.visible ? (now-raw.timestampNanos)/MS : -1) + " vision=" + cycle.rejection;
        session.sample(phase, now, ticks, yaw, imu.yawRateRadiansPerSecond(), wheels, wheels, details);
        telemetry.addData("FLOWER V1", "%s / %d ms left", phase, TimedRoute.DEADLINE_MS-elapsed);
    }

    private void finish(String reason) {
        terminal = true;
        try { TimedAuto.stopAll(drive, shooter, intake); }
        finally {
            String result = "END " + reason + " lift=" + liftCommand
                    + (cycle == null ? "" : " leg=" + cycle.leg + " xy=" + cycle.x + "," + cycle.y
                    + " headingDeg=" + Math.toDegrees(cycle.heading) + " vision=" + cycle.rejection)
                    + " elapsedMs=" + (start == 0 ? 0 : (System.nanoTime()-start)/MS);
            if (session != null) session.finish(result);
            telemetry.addLine(result);
        }
    }

    @Override public void stop() {
        try { finish("FTC STOP"); }
        finally {
            try { if (snapshot != null) snapshot.close(); }
            finally {
                synchronized (this) { closed = true; }
                if (camera != null) camera.close();
            }
        }
    }
}
