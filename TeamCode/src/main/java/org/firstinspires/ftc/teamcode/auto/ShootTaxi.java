package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import java.util.List;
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
        telemetry.addLine("FIRES AT START / front against wall / clear rear for reverse at 26 s");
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
                    boolean ready = channelsReady();
                    WheelSpeeds output = run.step(System.nanoTime(), ticks, yaw, ready);
                    if (run.phase == Phase.TAXI && run.timeAvailable(System.nanoTime())) {
                        drive.setAutonomousWheelSpeeds(output);
                        run.timeAvailable(System.nanoTime());
                    }
                }
            } catch (RuntimeException e) {
                run.abort("Hardware I/O " + e);
            } finally {
                if (run.done()) drive.stop();
            }
        }
        telemetry.addData("SHOOT TAXI", "%s / %.1f ticks / %s", run.phase, run.motion.position, run.reason);
    }

    @Override public void stop() {
        try {
            if (drive != null) drive.stop();
        } finally {
            try { if (run != null) run.abort("FTC STOP"); }
            finally { if (snapshot != null) snapshot.close(); }
        }
    }

    enum Phase { SPINUP, FEED, WAIT, TAXI, COMPLETE, ABORT }

    static final class Run {
        private static final long MS = 1_000_000L;
        private static final long TAXI_MS = 26000, STOP_MS = 28500;
        // Reserve 500 ms for braking and allow at least 1750 ms for powered travel.
        private static final long POWER_END_MS = STOP_MS - 500, MIN_DRIVE_MS = 1750;
        static final double TARGET = .270 / DryRoute.measuredScale(SafeCalibration.REPORTED_MM, 387.75);
        final MotionPrimitive.Straight motion = new MotionPrimitive.Straight(TARGET, .40);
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
            else if (elapsed >= STOP_MS || (elapsed >= POWER_END_MS && !motion.braking))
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
            if (phase == Phase.SPINUP || phase == Phase.FEED) {
                if (shot.scoringPhase() == null) shot.startTaxi();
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
            // Qualify rest before departure. Straight accumulates travel only after the request.
            if (elapsed < TAXI_MS - 500) return WheelSpeeds.STOP;
            if (phase == Phase.WAIT && elapsed >= TAXI_MS) {
                if (POWER_END_MS - elapsed < MIN_DRIVE_MS || !motion.ready) {
                    abort("Late or unsettled start");
                    return WheelSpeeds.STOP;
                }
                phase = Phase.TAXI;
            }
            WheelSpeeds output = motion.step(now, ticks, yaw, phase == Phase.TAXI ? -1 : 0);
            if (motion.done) {
                if (motion.settled) phase = Phase.COMPLETE;
                else abort(motion.state);
            }
            return output;
        }
    }
}
