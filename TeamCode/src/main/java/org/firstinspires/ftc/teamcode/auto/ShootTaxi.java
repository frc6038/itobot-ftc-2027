package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import java.util.List;
import org.firstinspires.ftc.teamcode.drive.DriveIntent;
import org.firstinspires.ftc.teamcode.drive.MecanumKinematics;
import org.firstinspires.ftc.teamcode.math.AngleMath;
import org.firstinspires.ftc.teamcode.config.RobotConfig.Intake;
import org.firstinspires.ftc.teamcode.control.RevImuHeadingSource;
import org.firstinspires.ftc.teamcode.drive.RevMecanumDriveIO;
import org.firstinspires.ftc.teamcode.drive.WheelSpeeds;
import org.firstinspires.ftc.teamcode.mechanisms.intake.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.mechanisms.intake.RevIntakeIO;
import org.firstinspires.ftc.teamcode.mechanisms.shooter.ShooterSubsystem;

@Autonomous(name = "ITOBOT: SHOOT TAXI", group = "Competition")
public final class ShootTaxi extends OpMode {
    private RevMecanumDriveIO drive;
    private RevImuHeadingSource imu;
    private DriveSnapshot snapshot;
    private List<DcMotorEx> motors;
    private Run run;
    private AutoSession session;

    @Override public void init() {
        ShootOnly.zeroMotors(hardwareMap.getAll(DcMotor.class));
        drive = new RevMecanumDriveIO(hardwareMap);
        imu = new RevImuHeadingSource(hardwareMap);
        RevIntakeIO io = new RevIntakeIO(hardwareMap);
        IntakeSubsystem intake = new IntakeSubsystem(io, Intake.INTAKE_POWER,
                Intake.OUTTAKE_POWER, Intake.TRIGGER_DEADBAND);
        run = new Run(new ShootOnly.Run(new ShooterSubsystem(hardwareMap, false),
                intake, io::channelReady, System::nanoTime));
        motors = hardwareMap.getAll(DcMotorEx.class);
        snapshot = new DriveSnapshot(hardwareMap, 3); // FL, FR, RL only
        session = AutoSession.open(this);
        telemetry.addLine("FIRES AT START / aim at HIVE / clear chassis LEFT for strafe at 26 s");
    }

    private boolean channelsReady() {
        if (!drive.autonomousChannelsReady()) return false;
        for (DcMotorEx motor : motors) {
            if (!motor.isMotorEnabled() || motor.isOverCurrent()
                    || motor.getMode() != DcMotor.RunMode.RUN_WITHOUT_ENCODER) return false;
        }
        return true;
    }

    @Override public void start() {
        run.start(System.nanoTime());
        loop();
    }

    @Override public void loop() {
        if (!run.done()) {
            try {
                if (run.timeAvailable(System.nanoTime())) {
                    int[] ticks = snapshot.read(drive);
                    double yaw = imu.checkedHeadingRadians(System.nanoTime());
                    boolean ready = channelsReady() && session.failure == null;
                    WheelSpeeds output = run.step(System.nanoTime(), ticks, yaw, ready);
                    if (run.phase == Phase.TAXI && run.timeAvailable(System.nanoTime())) {
                        drive.setShootTaxiLeft(output);
                        session.offer(run.log(System.nanoTime(), output));
                        run.timeAvailable(System.nanoTime());
                    }
                }
            } catch (RuntimeException e) {
                run.abort("Hardware I/O " + e);
            } finally {
                if (run.done()) {
                    drive.stop();
                    session.finish("END " + run.log(System.nanoTime(), WheelSpeeds.STOP));
                }
            }
        }
        telemetry.addData("SHOOT TAXI", "%s / %s", run.phase, run.reason);
    }

    @Override public void stop() {
        try {
            if (drive != null) drive.stop();
        } finally {
            try { if (run != null) run.abort("FTC STOP"); }
            finally {
                if (session != null) session.finish("END " + run.log(System.nanoTime(), WheelSpeeds.STOP));
                if (snapshot != null) snapshot.close();
            }
        }
    }

    enum Phase { SPINUP, FEED, WAIT, TAXI, COMPLETE, ABORT }

    static final class Run {
        private static final long MS = 1_000_000L;
        private static final long TAXI_MS = 26000, STOP_MS = 28500;
        private static final long POWER_END_MS = 28000, DURATION_MS = 1200;
        private final MecanumKinematics mixer = new MecanumKinematics();
        private final int[] prior = new int[3], delta = new int[3], checkpoint = new int[3];
        private long last, quiet, departure, check;
        private double initialYaw = Double.NaN, previousYaw, deviation;
        private final ShootOnly.Run shot;
        private long start;
        Phase phase;
        String reason = "";

        Run(ShootOnly.Run shot) { this.shot = shot; }

        void start(long now) {
            if (phase != null) return;
            start = now;
            phase = Phase.SPINUP;
        }

        boolean done() { return phase == Phase.COMPLETE || phase == Phase.ABORT; }

        void abort(String why) {
            phase = Phase.ABORT;
            reason = why;
            if (shot.scoringPhase() != TimedRoute.Phase.COMPLETE) shot.stop(why);
        }

        boolean timeAvailable(long now) {
            if (done() || phase == null) return false;
            long elapsed = (now - start) / MS;
            if (elapsed >= TimedRoute.DEADLINE_MS) abort("Deadline");
            else if (elapsed >= STOP_MS || (elapsed >= POWER_END_MS && phase == Phase.TAXI))
                abort("Taxi timeout");
            else if (elapsed >= TAXI_MS && (phase == Phase.SPINUP || phase == Phase.FEED))
                abort("Scoring overrun");
            return !done();
        }

        WheelSpeeds step(long now, int[] ticks, double yaw, boolean ready) {
            if (!timeAvailable(now)) return WheelSpeeds.STOP;
            if (!ready || !Double.isFinite(yaw) || ticks == null || ticks.length != 3) {
                abort("Motor channel, overcurrent or sensor fault");
                return WheelSpeeds.STOP;
            }
            if (Double.isNaN(initialYaw)) initialYaw = yaw;
            deviation = AngleMath.normalizeRadians(yaw - initialYaw);
            if (phase == Phase.SPINUP || phase == Phase.FEED) {
                if (shot.scoringPhase() == null) shot.start();
                else shot.step();
                switch (shot.scoringPhase()) {
                    case ABORT: abort(shot.status); break;
                    case FEED: phase = Phase.FEED; break;
                    case COMPLETE: phase = Phase.WAIT; break;
                    default: break;
                }
                return WheelSpeeds.STOP;
            }
            long elapsed = (now - start) / MS;
            if (elapsed < TAXI_MS - 500) return WheelSpeeds.STOP;
            if (phase == Phase.WAIT && POWER_END_MS - elapsed < DURATION_MS)
                return fault("Late or unsettled start");
            if (Math.abs(deviation) > Math.toRadians(10)) return fault("Heading limit");
            if (last == 0) {
                quiet = now;
            } else {
                double dt = (now - last) * 1e-9;
                double dh = Math.abs(AngleMath.normalizeRadians(yaw - previousYaw));
                if (dt <= 0 || dt > .1 || dh > 5 * dt + .015) return fault("Loop gap or IMU jump");
                if (dh > .002) quiet = now;
                for (int i = 0; i < 3; i++) {
                    int change = ticks[i] - prior[i];
                    if (Math.abs((long)change) > 2800 * dt + 2) return fault("Encoder jump " + i);
                    if (change != 0) quiet = now;
                    if (phase == Phase.TAXI) delta[i] += change;
                }
            }
            last = now;
            previousYaw = yaw;
            System.arraycopy(ticks, 0, prior, 0, 3);
            if (elapsed < TAXI_MS) return WheelSpeeds.STOP;
            if (phase == Phase.WAIT) {
                if (now - quiet < 250 * MS)
                    return fault("Late or unsettled start");
                phase = Phase.TAXI;
                departure = check = now;
            }
            long age = now - departure;
            // FL runs negative, FR and RL positive. RR has no working encoder.
            boolean due = now - check >= (check == departure ? 350 : 200) * MS;
            for (int i = 0; i < 3; i++) {
                int progress = (i == 0 ? -1 : 1) * (delta[i] - checkpoint[i]);
                if (progress < -5) return fault("Reversed encoder " + i);
                if (due && progress < 3) return fault("Stall " + i);
                if (due) checkpoint[i] = delta[i];
            }
            if (due) check = now;
            if (age >= DURATION_MS * MS) {
                phase = Phase.COMPLETE;
                reason = "Timed strafe complete";
                return WheelSpeeds.STOP;
            }
            double power = Math.min(.30, 2.2 * age * 1e-9);
            double limit = Math.min(.10, power / 3);
            double trim = Math.max(-limit, Math.min(limit, .7 * deviation));
            return mixer.toWheelSpeeds(new DriveIntent(-power, 0, trim));
        }

        private WheelSpeeds fault(String why) {
            abort(why);
            return WheelSpeeds.STOP;
        }

        String log(long now, WheelSpeeds w) {
            return "phase=" + phase + " moveMs=" + (departure == 0 ? 0 : (now - departure) / MS)
                    + " deltaFL_FR_RL=" + java.util.Arrays.toString(delta)
                    + " powerFL_FR_RL_RR=" + w.frontLeft + "," + w.frontRight + "," + w.rearLeft + "," + w.rearRight
                    + " headingErrorDeg=" + Math.toDegrees(deviation) + " reason=" + reason;
        }
    }
}
