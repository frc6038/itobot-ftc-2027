package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import java.util.Arrays;
import org.firstinspires.ftc.teamcode.config.RobotConfig.Drive;
import org.firstinspires.ftc.teamcode.control.RevImuHeadingSource;
import org.firstinspires.ftc.teamcode.drive.AutoDrive;
import org.firstinspires.ftc.teamcode.drive.RevMecanumDriveIO;
import org.firstinspires.ftc.teamcode.drive.WheelSpeeds;
import org.firstinspires.ftc.teamcode.mechanisms.intake.RevIntakeIO;
import org.firstinspires.ftc.teamcode.mechanisms.lift.DualServoLift;
import org.firstinspires.ftc.teamcode.mechanisms.shooter.FlowerShaftTrial;

/** One manually held measurement per INIT. No autonomous route or stored approvals. */
@Autonomous(name = "ITOBOT: FLOWER V3 DIAG", group = "Diagnostics")
public final class FlowerV3Diagnostic extends OpMode {
    enum Trial {
        SPIN_90, SPIN_100, DOWN, UP, LEFT_34, RIGHT_34, LEFT_123, RIGHT_123, FIRE_90, FIRE_100;
        boolean fire() { return this == FIRE_90 || this == FIRE_100; }
        boolean shaft() { return fire() || this == SPIN_90 || this == SPIN_100; }
        double degrees() {
            switch (this) {
                case LEFT_34: return 34.281081;
                case RIGHT_34: return -34.281081;
                case LEFT_123: return 123.451733;
                case RIGHT_123: return -123.451733;
                default: return 0;
            }
        }
        double cap() { return Math.abs(degrees()) < 40 ? .45 : .60; }
    }

    private static final long MS = 1_000_000L;
    private final FlowerRest rest = new FlowerRest();
    private Trial trial = Trial.SPIN_90;
    private RevMecanumDriveIO drive;
    private DcMotorEx[] motors;
    private DriveSnapshot snapshot;
    private RevImuHeadingSource imu;
    private RevIntakeIO intake;
    private DualServoLift lift;
    private FlowerShaftTrial shaft;
    private AutoSession log;
    private MotionPrimitive.Turn pivot;
    private boolean terminal, pressed, released, powered, x, y;
    private long start, command, feed, brake, shaftStill, lastLog;
    private long first = -1, last = -1;
    private int priorTicks;

    @Override public void init() {
        try {
            log = AutoSession.open(this);
            drive = new RevMecanumDriveIO(hardwareMap);
            drive.stop();
            motors = new DcMotorEx[]{
                hardwareMap.get(DcMotorEx.class,Drive.FRONT_LEFT_NAME),
                hardwareMap.get(DcMotorEx.class,Drive.FRONT_RIGHT_NAME),
                hardwareMap.get(DcMotorEx.class,Drive.REAR_LEFT_NAME),
                hardwareMap.get(DcMotorEx.class,Drive.REAR_RIGHT_NAME)};
            imu = new RevImuHeadingSource(hardwareMap);
            intake = new RevIntakeIO(hardwareMap);
            shaft = new FlowerShaftTrial(hardwareMap);
            lift = new DualServoLift(hardwareMap);
            init_loop();
        } catch (RuntimeException e) { finish("INIT "+e); }
    }

    @Override public void init_loop() {
        if (terminal) return;
        boolean l = gamepad1.dpad_left, r = gamepad1.dpad_right;
        Trial[] options = Trial.values();
        if (!pressed && l != r)
            trial = options[(trial.ordinal()+(l ? options.length-1 : 1))%options.length];
        pressed = l || r;
        telemetry.addData("D-pad L/R",trial);
        telemetry.addLine(trial.fire() ? "LIVE FIRE: clear range. Hold RT too." : "Clear mechanism and pivot area");
        telemetry.addLine("Release controls after START. Hold LB+RB+A. B stops.");
    }

    @Override public void start() {
        if (terminal) return;
        start = System.nanoTime();
        try {
            snapshot = new DriveSnapshot(hardwareMap,3);
            if (trial.degrees() != 0) {
                pivot = new MotionPrimitive.Turn(Math.toRadians(Math.abs(trial.degrees())));
                pivot.allowScrub = true;
            }
            if (trial == Trial.UP || trial == Trial.DOWN) {
                lift.confirmHardware();
                lift.start();
            }
            log.offer("selection="+trial+" ns="+start);
        } catch (RuntimeException e) { finish("START "+e); }
    }

    private boolean held() {
        return gamepad1.left_bumper && gamepad1.right_bumper && gamepad1.a
                && (!trial.fire() || gamepad1.right_trigger > .8);
    }

    private boolean cancel(long now) {
        if (gamepad1.b || command != 0 && !held()) finish("Operator stop");
        else if (now < start || now-start >= (TimedRoute.DEADLINE_MS-150)*MS) finish("Deadline");
        else if (log.failure != null) finish(log.failure);
        return terminal;
    }

    @Override public void loop() {
        if (terminal) return;
        try {
            long begin = System.nanoTime();
            if (cancel(begin)) return;
            int[] ticks = snapshot.read(drive);
            double yaw = imu.checkedHeadingRadians(System.nanoTime());
            double rate = imu.yawRateRadiansPerSecond();
            if (!drive.autonomousChannelsReady() || !intake.channelReady())
                throw new IllegalStateException("Drive/intake fault");
            for (DcMotorEx motor : motors)
                if (motor.isOverCurrent()) throw new IllegalStateException("Drive overcurrent");
            if (trial.shaft()) shaft.read();
            long now = System.nanoTime();
            if (cancel(now)) return;
            if (now-begin >= 100*MS) { finish("Late read"); return; }
            rest.sample(now,ticks,yaw,rate,powered);
            if (command == 0) {
                if (!gamepad1.left_bumper && !gamepad1.right_bumper && !gamepad1.a
                        && !gamepad1.x && !gamepad1.y && gamepad1.right_trigger < .1) released = true;
                if (shaftStill == 0 || shaft.speed != 0 || priorTicks != shaft.ticks) shaftStill = now;
                priorTicks = shaft.ticks;
                boolean ready = released && rest.quiet && (!trial.shaft() || now-shaftStill >= 250*MS)
                        && (pivot == null || pivot.ready);
                telemetry.addData("Trial / ready",trial+" / "+ready);
                if (held() && !ready) released = false;
                if (!held() || !ready) {
                    if (pivot != null) {
                        pivot.step(now,ticks,yaw,0);
                        if (pivot.done) finish(pivot.state);
                    }
                    return;
                }
                if (cancel(System.nanoTime()) || !held()) return;
                if (trial.shaft()) shaft.start(trial == Trial.SPIN_100 || trial == Trial.FIRE_100);
                else if (pivot == null) lift.updateDirect(trial == Trial.UP,trial == Trial.DOWN);
                command = System.nanoTime();
                if (trial.shaft()) shaft.written(command/MS);
                log.offer("commandNs="+command+" trial="+trial);
                x = gamepad1.x;
                y = gamepad1.y;
                if (pivot == null) {
                    if (!lift.fault().isEmpty()) finish(lift.fault());
                    return;
                }
            }
            if (pivot == null && !rest.quiet) { finish("Chassis movement"); return; }
            if (cancel(System.nanoTime())) return;
            long elapsed = Math.max(0,(now-command)/MS);
            if (pivot != null) {
                if (elapsed >= 5000) { finish("Pivot timeout"); return; }
                WheelSpeeds w = pivot.step(now,ticks,yaw,trial.degrees() > 0 ? 1 : -1);
                if (Math.abs(w.frontLeft) > trial.cap())
                    w = AutoDrive.mix(0,Math.copySign(trial.cap(),w.frontLeft));
                drive.setAutonomousWheelSpeeds(w);
                drivePowerForLog = w.frontLeft;
                if (drive.forwardLimited() || drive.forwardUnobserved()) { finish("Drive inhibited"); return; }
                boolean moving = MotionPrimitive.PivotRest.powered(w);
                if (powered && !moving) brake = System.nanoTime();
                if (moving) brake = 0;
                powered = moving;
                if (pivot.done && (!pivot.settled || rest.quiet)) {
                    log.offer("angleDeg="+Math.toDegrees(pivot.turn)+" brakeNs="+brake+" settledNs="+now);
                    finish(pivot.state);
                    return;
                }
            } else if (trial.shaft()) {
                shaft.sample(now/MS);
                if (!shaft.feeding && elapsed >= 4000) { finish("Spin window ended"); return; }
                if (trial.fire() && !shaft.feeding && elapsed >= 3000 && shaft.canFeed(now/MS)) {
                    if (cancel(System.nanoTime())) return;
                    shaft.beginFeed(now/MS);
                    intake.setPower(1);
                    feed = System.nanoTime();
                    log.offer("feedNs="+feed+" spinMs="+(feed-command)/MS);
                    x = gamepad1.x;
                    y = gamepad1.y;
                    return;
                }
                if (shaft.feeding && now-feed >= TimedRoute.FEED_MS*MS) {
                    finish("Feed complete");
                    return;
                }
                if (shaft.feeding && gamepad1.x && !x && first < 0) {
                    first = (now-feed)/MS;
                    log.offer("observedFirstMs="+first);
                }
                if (shaft.feeding && gamepad1.y && !y && first >= 0 && last < 0) {
                    last = (now-feed)/MS;
                    log.offer("observedLastMs="+last);
                }
            } else {
                lift.checkPwm();
                if (!lift.fault().isEmpty()) { finish(lift.fault()); return; }
                if (elapsed >= 3000) { finish("Lift observation timeout"); return; }
                if (gamepad1.x && !x) { finish("Observed both settled ms="+elapsed); return; }
            }
            x = gamepad1.x;
            y = gamepad1.y;
            if (trial.fire()) telemetry.addLine("X first / Y last exit");
            if (trial == Trial.UP || trial == Trial.DOWN) telemetry.addLine("X when both settled");
            if (now-lastLog >= 15*MS) {
                lastLog = now;
                log.offer("ns="+now+" ms="+elapsed+" enc="+Arrays.toString(ticks)
                        +" maxAbsTps="+rest.peakTicksPerSecond+" yaw="+yaw+" rate="+rate+" stationary="+rest.quiet
                        +(trial.shaft() ? " right="+shaft.ticks+" shaftTps="+shaft.speed+" V="+shaft.volts
                        +" readyMs="+shaft.readyMs+" feed="+shaft.feeding : "")
                        +(pivot == null ? "" : " powerLeft="+drivePowerForLog+" brakeNs="+brake));
            }
            telemetry.addData("Held trial / ms",trial+" / "+elapsed);
            if (trial.shaft()) telemetry.addData("tps / ready ms / feed",shaft.speed+" / "+shaft.readyMs+" / "+shaft.feeding);
        } catch (RuntimeException e) { finish("Fault "+e); }
    }

    private double drivePowerForLog;

    private void finish(String reason) {
        terminal = true;
        try {
            try { if (drive != null) drive.stop(); }
            finally {
                try { if (shaft != null) shaft.stop(); }
                finally { if (intake != null) intake.setPower(0); }
            }
        } finally {
            long end = System.nanoTime();
            String result = trial+" "+reason+" elapsedMs="+(command == 0 ? -1 : (end-command)/MS)
                    +" brakeToEndMs="+(brake == 0 ? -1 : (end-brake)/MS)
                    +" readyMs="+(shaft == null ? -1 : shaft.readyMs)+" firstMs="+first+" lastMs="+last;
            if (log != null) log.finish("END "+result);
            telemetry.addLine(result);
        }
    }

    @Override public void stop() {
        try { if (!terminal) finish("FTC STOP"); }
        finally { if (snapshot != null) snapshot.close(); }
    }
}
