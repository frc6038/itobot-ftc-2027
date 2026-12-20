package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.auto.TimedRoute.Phase.FEED;
import static org.firstinspires.ftc.teamcode.auto.TimedRoute.Phase.SPINUP;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import java.util.function.BooleanSupplier;
import java.util.function.LongSupplier;
import org.firstinspires.ftc.teamcode.config.RobotConfig.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.intake.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.mechanisms.intake.RevIntakeIO;
import org.firstinspires.ftc.teamcode.mechanisms.shooter.ShooterSubsystem;

@Autonomous(name = "ITOBOT: SHOOT ONLY", group = "Competition")
public final class ShootOnly extends OpMode {
    private Run run;

    @Override public void init() {
        run = createRun(hardwareMap, 0);
        telemetry.addLine("SHOOT ONLY / FIRES AT START / NO DRIVE");
    }

    static Run createRun(HardwareMap hardwareMap, long delayMs) {
        // Only INIT touches the drive motors. Never acquire a drive controller or lift.
        zeroMotors(hardwareMap.getAll(DcMotor.class));
        RevIntakeIO io = new RevIntakeIO(hardwareMap);
        IntakeSubsystem intake = new IntakeSubsystem(io, Intake.INTAKE_POWER,
                Intake.OUTTAKE_POWER, Intake.TRIGGER_DEADBAND);
        return new Run(new ShooterSubsystem(hardwareMap, false), intake, io::channelReady,
                System::nanoTime, delayMs);
    }

    static void zeroMotors(Iterable<DcMotor> motors) {
        RuntimeException fault = null;
        for (DcMotor motor : motors) {
            try { motor.setPower(0); }
            catch (RuntimeException e) { fault = e; }
        }
        if (fault != null) throw fault;
    }

    @Override public void start() { run.start(); }

    @Override public void loop() {
        run.step();
        telemetry.addData("SHOOT ONLY", run.status);
    }

    @Override public void stop() {
        if (run != null) run.stop("FTC STOP");
    }

    static final class Run {
        private static final long MS = 1_000_000L;
        private final ShooterSubsystem shooter;
        private final IntakeSubsystem intake;
        private final BooleanSupplier intakeReady;
        private final LongSupplier clock;
        private final long delayNs;
        private long start, since;
        private boolean started, terminal, completed;
        private TimedRoute.Phase phase;
        String status = "Ready";

        Run(ShooterSubsystem shooter, IntakeSubsystem intake, BooleanSupplier intakeReady, LongSupplier clock) {
            this(shooter, intake, intakeReady, clock, 0);
        }

        Run(ShooterSubsystem shooter, IntakeSubsystem intake, BooleanSupplier intakeReady,
                LongSupplier clock, long delayMs) {
            this.delayNs = delayMs * MS;
            this.shooter = shooter;
            this.intake = intake;
            this.intakeReady = intakeReady;
            this.clock = clock;
        }

        TimedRoute.Phase scoringPhase() {
            if (!terminal) return phase;
            return completed ? TimedRoute.Phase.COMPLETE : TimedRoute.Phase.ABORT;
        }

        void start() {
            if (started || terminal) return;
            started = true;
            start = clock.getAsLong();
            step();
        }

        private boolean expired(long now) {
            if (now - start < TimedRoute.DEADLINE_MS * MS) return false;
            stop("Deadline");
            return true;
        }

        void step() {
            if (!started || terminal) return;
            try {
                long now = clock.getAsLong();
                if (expired(now)) return;
                // The global deadline includes the wait. Spin-up still starts after motor writes.
                if (phase == null && now - start < delayNs) {
                    long remaining = delayNs - (now - start);
                    status = "Wait " + ((remaining + MS - 1) / MS) + " ms";
                    return;
                }
                if (phase == FEED && now - since >= TimedRoute.FEED_MS * MS) {
                    stop("Complete");
                    completed = true;
                    return;
                }
                if (!intakeReady.getAsBoolean()) { stop("Intake channel fault"); return; }
                if (expired(clock.getAsLong())) return;
                if (phase == null) shooter.startRedDirectShoot();
                else shooter.update();
                if (!shooter.bothCommanded() || !shooter.gate.fault.isEmpty()) {
                    stop("Shooter fault " + shooter.gate.fault);
                    return;
                }
                now = clock.getAsLong();
                if (expired(now)) return;
                if (phase == null) {
                    phase = SPINUP;
                    since = now;
                } else if (phase == SPINUP && now - since >= TimedRoute.SPINUP_MS * MS) {
                    if (!TimedAuto.applyScoring(SPINUP, FEED, shooter, intake)) {
                        stop("Feed interlock");
                        return;
                    }
                    phase = FEED;
                    since = clock.getAsLong();
                    if (expired(since)) return;
                }
                status = phase.name();
            } catch (RuntimeException e) {
                stop("Hardware I/O " + e);
            }
        }

        void stop(String reason) {
            terminal = true;
            status = reason;
            TimedAuto.stopAll(null, shooter, intake);
        }
    }
}
