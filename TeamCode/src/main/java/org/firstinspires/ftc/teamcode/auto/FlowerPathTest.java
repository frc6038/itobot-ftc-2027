package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import org.firstinspires.ftc.teamcode.config.RobotConfig.Drive;
import org.firstinspires.ftc.teamcode.control.RevImuHeadingSource;
import org.firstinspires.ftc.teamcode.drive.RevMecanumDriveIO;
import org.firstinspires.ftc.teamcode.mechanisms.intake.RevIntakeIO;
import org.firstinspires.ftc.teamcode.mechanisms.lift.DualServoLift;
import org.firstinspires.ftc.teamcode.mechanisms.shooter.ShooterSubsystem;

@Autonomous(name = "ITOBOT: FLOWER PATH TEST", group = "Diagnostics")
public final class FlowerPathTest extends OpMode {
    private RevMecanumDriveIO drive;
    private DcMotorEx[] motors;
    private DriveSnapshot snapshot;
    private RevImuHeadingSource imu;
    private DualServoLift lift;
    private ShooterSubsystem shooter;
    private RevIntakeIO intake;
    private AutoSession log;
    private FlowerPath path;
    private boolean terminal, up;

    @Override public void init() {
        try {
            log = AutoSession.open(this);
            drive = new RevMecanumDriveIO(hardwareMap);
            drive.stop();
            shooter = new ShooterSubsystem(hardwareMap,false);
            shooter.stop();
            intake = new RevIntakeIO(hardwareMap);
            motors = new DcMotorEx[]{
                hardwareMap.get(DcMotorEx.class,Drive.FRONT_LEFT_NAME),
                hardwareMap.get(DcMotorEx.class,Drive.FRONT_RIGHT_NAME),
                hardwareMap.get(DcMotorEx.class,Drive.REAR_LEFT_NAME),
                hardwareMap.get(DcMotorEx.class,Drive.REAR_RIGHT_NAME)};
            imu = new RevImuHeadingSource(hardwareMap);
            lift = new DualServoLift(hardwareMap);
            lift.confirmHardware();
            lift.start();
            telemetry.addLine("DRY PATH / INIT X retract lift / verify both UP before START");
        } catch (RuntimeException e) { finish("Init "+e); }
    }

    @Override public void init_loop() {
        if (terminal) return;
        try {
            if (gamepad1.b) { finish("B abort"); return; }
            if (gamepad1.x && !up) {
                lift.updateDirect(true,false);
                up = true;
            }
            lift.checkPwm();
            if (!lift.fault().isEmpty()) { finish(lift.fault()); return; }
            telemetry.addLine(up ? "Verify both UP, clear route. START drives. B abort."
                    : "Press X to retract both servos");
            telemetry.addLine("Front at audience wall, 270 deg / NO SHOT");
        } catch (RuntimeException e) { finish("Lift "+e); }
    }

    @Override public void start() {
        if (terminal) return;
        path = new FlowerPath(System.nanoTime());
        if (!up || gamepad1.b) { finish("INIT X required or B"); return; }
        try { snapshot = new DriveSnapshot(hardwareMap,3); }
        catch (RuntimeException e) { finish("Snapshot "+e); }
    }

    private boolean cancel(long now) {
        if (gamepad1.b) finish("B abort");
        else if (now-path.start >= (TimedRoute.DEADLINE_MS-150)*FlowerCycle.MS) finish("Deadline");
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
            if (!drive.autonomousChannelsReady()) { finish("Drive channels"); return; }
            for (DcMotorEx m : motors)
                if (m.isOverCurrent()) { finish("Drive overcurrent"); return; }
            lift.checkPwm();
            if (!lift.fault().isEmpty()) { finish(lift.fault()); return; }
            long now = System.nanoTime();
            if (cancel(now)) return;
            if (now-begin >= 100_000_000L) { finish("Late sample"); return; }
            path.step(now,ticks,yaw,imu.yawRateRadiansPerSecond(),gamepad1.b);
            if (cancel(System.nanoTime())) return;
            if (path.done()) { finish(path.reason); return; }
            drive.setAutonomousWheelSpeeds(path.wheels);
            if (gamepad1.b || drive.forwardLimited() || drive.forwardUnobserved()) {
                finish(gamepad1.b ? "B abort" : "Drive inhibited");
                return;
            }
            if (!path.event.isEmpty()) log.offer(path.event);
            log.sample(path.phase(),now,ticks,yaw,imu.yawRateRadiansPerSecond(),path.wheels,path.wheels,
                    "elapsedMs="+(now-path.start)/FlowerCycle.MS+path.status());
            telemetry.addData("Dry path", "%s %.2f s / %.2f, %.2f in / %.1f deg",path.phase(),
                    (now-path.start)*1e-9,path.x,path.y,Math.toDegrees(path.heading));
        } catch (RuntimeException e) { finish("Hardware "+e); }
    }

    private void finish(String why) {
        terminal = true;
        long now = System.nanoTime();
        try {
            try { TimedAuto.stopAll(drive,shooter,null); }
            finally { if (intake != null) intake.setPower(0); }
        } finally {
            String result = "END "+why;
            if (path != null) {
                if (!path.event.isEmpty() && log != null) log.offer(path.event);
                result += " "+path.phase()+" elapsedMs="+(now-path.start)/FlowerCycle.MS
                        +" phaseMs="+(now-path.since)/FlowerCycle.MS+path.status();
            }
            if (log != null) log.finish(result);
            telemetry.addLine(result);
        }
    }

    @Override public void stop() {
        try { if (!terminal) finish("FTC STOP"); }
        finally { if (snapshot != null) snapshot.close(); }
    }
}
