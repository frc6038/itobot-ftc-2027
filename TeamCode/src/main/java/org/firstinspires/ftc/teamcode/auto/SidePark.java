package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.math.AngleMath.normalizeRadians;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import org.firstinspires.ftc.teamcode.BuildConfig;
import org.firstinspires.ftc.teamcode.config.RobotConfig.Drive;
import org.firstinspires.ftc.teamcode.config.RobotConfig.Intake;
import org.firstinspires.ftc.teamcode.config.RobotConfig.Shooter;
import org.firstinspires.ftc.teamcode.control.RevImuHeadingSource;
import org.firstinspires.ftc.teamcode.drive.AutoDrive;
import org.firstinspires.ftc.teamcode.drive.RevMecanumDriveIO;
import org.firstinspires.ftc.teamcode.drive.WheelSpeeds;

public abstract class SidePark extends OpMode {
    @Autonomous(name="ITOBOT: RED SIDE PARK", group="Competition")
    public static final class Red extends SidePark {
        public Red() { super(FieldRoute.IDENTITY); }
    }

    @Autonomous(name="ITOBOT: BLUE SIDE PARK", group="Competition")
    public static final class Blue extends SidePark {
        public Blue() { super(FieldRoute.BOTH); }
    }

    static final long MS = 1_000_000L, WAIT_MS = 15000;
    final FieldRoute field;
    private SidePark(FieldRoute field) { this.field = field; }

    /** Single continuous reverse profile. P1 changes only the sub-degree IMU trim. */
    static final class Run {
        private static final double IN_PER_TICK = DryRoute.measuredScale(SafeCalibration.REPORTED_MM,387.75)/Route.IN;
        final double[] x = {9.8428,10.0517,10.3781}, y = {130.0129,116.6184,87.5493};
        final double[] trim = new double[2];
        final double initial, first, total;
        final long start;
        final MotionPrimitive.Straight line;
        double heading, distance, wall;
        private double previousYaw;
        private boolean sampled;
        String reason = "";

        Run(FieldRoute field, long start) {
            this.start = start;
            initial = heading = Math.toRadians(field.heading(90));
            for (int i=0;i<3;i++) {
                x[i] = field.x(x[i]);
                y[i] = field.y(y[i]);
                if (i>0) trim[i-1] = normalizeRadians(Math.atan2(y[i-1]-y[i],x[i-1]-x[i])-initial);
            }
            wall = Math.min(x[0],144-x[0]);
            first = Math.hypot(x[1]-x[0],y[1]-y[0]);
            total = first + Math.hypot(x[2]-x[1],y[2]-y[1]);
            line = new MotionPrimitive.Straight(total/IN_PER_TICK,.60);
        }

        long elapsed(long now) { return (now-start)/MS; }

        WheelSpeeds stop(String why) {
            reason = why;
            return WheelSpeeds.STOP;
        }

        WheelSpeeds step(long now, int[] ticks, double yaw) {
            if (!reason.isEmpty()) return WheelSpeeds.STOP;
            if (now < start || elapsed(now) >= TimedRoute.DEADLINE_MS) return stop("Deadline");
            boolean wait = elapsed(now) < WAIT_MS;
            if (sampled) heading += normalizeRadians(yaw-previousYaw);
            previousYaw = yaw;
            sampled = true;
            WheelSpeeds w = line.step(now,ticks,yaw,!wait && line.ready ? -1 : 0);
            if (line.done && !line.settled) return stop(line.state);
            double offset = normalizeRadians(heading-initial);
            if (Math.abs(offset)>Math.toRadians(4)) return stop("Side heading");
            if (wait) return WheelSpeeds.STOP;
            if (line.sign == 0 && elapsed(now) >= WAIT_MS+500) return stop("Chassis not still");
            double progress = -line.position*IN_PER_TICK;
            wall += (progress-distance)*Math.sin(offset);
            distance = progress;
            if (wall < 8*Math.abs(Math.cos(offset))+7.7911*Math.abs(Math.sin(offset))+.5)
                return stop("Side clearance");
            if (line.done) return stop("P2 settled");
            double f = (w.frontLeft+w.frontRight)/2;
            if (f == 0) return WheelSpeeds.STOP;
            double limit = Math.min(.05,Math.abs(f)/3);
            double turn = Math.max(-limit,Math.min(limit,.7*(offset-trim[distance<first ? 0 : 1])));
            return AutoDrive.mix(-Math.min(Math.abs(f),.60-Math.abs(turn)),turn);
        }
    }

    private AutoSession log;
    private RevMecanumDriveIO drive;
    private RevImuHeadingSource imu;
    private DriveSnapshot snapshot;
    private DcMotorEx[] motors, inactive;
    private Run run;
    private boolean terminal, launched, firstCommand;

    @Override public void init() {
        try {
            log = AutoSession.open(this);
            drive = new RevMecanumDriveIO(hardwareMap);
            inactive = new DcMotorEx[]{hardwareMap.tryGet(DcMotorEx.class,Shooter.LEFT_NAME),
                    hardwareMap.tryGet(DcMotorEx.class,Shooter.RIGHT_NAME),
                    hardwareMap.tryGet(DcMotorEx.class,Shooter.FEEDER_NAME),
                    hardwareMap.tryGet(DcMotorEx.class,Intake.NAME)};
            RedDirectShoot.Run.zero(inactive);
            motors = new DcMotorEx[]{hardwareMap.get(DcMotorEx.class,Drive.FRONT_LEFT_NAME),
                    hardwareMap.get(DcMotorEx.class,Drive.FRONT_RIGHT_NAME),
                    hardwareMap.get(DcMotorEx.class,Drive.REAR_LEFT_NAME),
                    hardwareMap.get(DcMotorEx.class,Drive.REAR_RIGHT_NAME)};
            imu = new RevImuHeadingSource(hardwareMap);
            snapshot = new DriveSnapshot(hardwareMap,3);
            Run preview = new Run(field,0);
            telemetry.addData("SIDE PARK / 15 s WAIT","%.4f, %.4f / %.0f deg",preview.x[0],preview.y[0],field.heading(90));
            telemetry.addData("Source",BuildConfig.SOURCE_REVISION);
        } catch (RuntimeException e) { finish("Init "+e); }
    }

    @Override public void start() {
        if (terminal) return;
        run = new Run(field,System.nanoTime());
        log.offer("SIDE START ns="+run.start+" field="+field+" source="+BuildConfig.SOURCE_REVISION);
        loop();
    }

    private boolean cancelled(long now) {
        if (gamepad1.b) finish("B abort");
        else if (log.failure != null) finish(log.failure);
        else if (run.elapsed(now)>=TimedRoute.DEADLINE_MS) finish("Deadline");
        return terminal;
    }

    @Override public void loop() {
        if (terminal) return;
        try {
            long begin = System.nanoTime();
            if (cancelled(begin)) return;
            int[] ticks = snapshot.read(drive);
            double yaw = imu.checkedHeadingRadians(System.nanoTime());
            if (!drive.autonomousChannelsReady()) { finish("Drive channel"); return; }
            for (DcMotorEx m : motors) if (m.isOverCurrent()) { finish("Drive overcurrent"); return; }
            long now = System.nanoTime();
            if (now-begin >= 100*MS) { finish("Late command"); return; }
            WheelSpeeds w = run.step(now,ticks,yaw);
            if (!run.reason.isEmpty()) { finish(run.reason); return; }
            if (cancelled(System.nanoTime())) return;
            long elapsed = run.elapsed(now);
            if (elapsed < WAIT_MS) {
                drive.stop();
                RedDirectShoot.Run.zero(inactive);
                telemetry.addData("SIDE PARK WAIT","%.2f s",(WAIT_MS-elapsed)/1000.0);
            } else {
                if (!launched) log.offer("SIDE WAIT COMPLETE ns="+now+" elapsedMs="+elapsed);
                launched = true;
                long write = System.nanoTime();
                drive.setAutonomousWheelSpeeds(w);
                if (drive.forwardLimited() || drive.forwardUnobserved()) { finish("Drive inhibited"); return; }
                if (!firstCommand && w.frontLeft!=0) {
                    log.offer("SIDE FIRST NONZERO ns="+write+" elapsedMs="+run.elapsed(write));
                    firstCommand = true;
                }
            }
            String phase = !launched ? "SIDE_WAIT" : run.distance<run.first ? "TO_P1" : "TO_P2";
            log.sample(phase,now,ticks,yaw,imu.yawRateRadiansPerSecond(),w,w,
                    "elapsedMs="+elapsed+" distanceIn="+run.distance+" pivotWallIn="+run.wall);
            telemetry.addData(phase,"%.2f / %.2f in",run.distance,run.total);
        } catch (RuntimeException e) { finish("Hardware "+e); }
    }

    private void finish(String why) {
        terminal = true;
        try { if (drive!=null) drive.stop(); }
        finally {
            if (inactive!=null) RedDirectShoot.Run.zero(inactive);
            String result = "END "+why+(run==null ? "" : " elapsedMs="+run.elapsed(System.nanoTime())+" in="+run.distance);
            if (log!=null) log.finish(result);
            telemetry.addLine(result);
        }
    }

    @Override public void stop() {
        try { if (!terminal) finish("FTC STOP"); }
        finally { if (snapshot!=null) snapshot.close(); }
    }
}
