package org.firstinspires.ftc.teamcode.mechanisms.shooter;

import static com.qualcomm.robotcore.hardware.DcMotor.RunMode.RUN_WITHOUT_ENCODER;
import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.*;

import static org.firstinspires.ftc.teamcode.config.RobotConfig.Shooter.*;

import com.qualcomm.robotcore.hardware.*;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import java.util.function.DoubleSupplier;
import java.util.function.LongSupplier;

/** Single owner of the two shaft motors and feeder. */
public final class ShooterSubsystem {
    enum Run {
        OFF,
        LEFT_PULSE,
        RIGHT_PULSE,
        BASELINE,
        TRIAL,
        COMPETITION, LEGACY_TELEOP, LEGACY_AUTO, RED_DIRECT, SHOOT_TAXI;

        boolean legacy() {
            return this == LEGACY_TELEOP || this == LEGACY_AUTO || this == RED_DIRECT || this == SHOOT_TAXI;
        }

        boolean controlled() {
            return this == TRIAL || this == COMPETITION;
        }

        boolean pulse() {
            return this == LEFT_PULSE || this == RIGHT_PULSE;
        }
    }

    private final DcMotorEx left, right, feeder;
    private final LongSupplier clock;
    private final DoubleSupplier voltage;
    private final boolean disabled, validated;
    private final double leftMax, rightMax;
    private final ShaftController controller;
    public final SpeedGate gate;
    private Run run = Run.OFF;
    private DcMotorEx coasting;
    private long lastSample, lastCurrent;
    private long legacyStarted;
    private int rightDelta, acceptedTicks;
    private double leftCommand, rightCommand, feederCommand, sampledSpeed = Double.NaN;

    public boolean readyToFeed() {
        if (!run.legacy()) return run == Run.COMPETITION && gate.ready;
        return bothCommanded() && gate.fault.isEmpty()
                && clock.getAsLong() - legacyStarted >= LEGACY_SPINUP_MS;
    }

    public boolean bothCommanded() { return leftCommand > 0 && rightCommand > 0; }

    /** Last successful SDK power writes, not inferred motor torque. */
    public String autoStatus() {
        return "mode=" + run + " shooterLeft=" + leftCommand + " shooterRight=" + rightCommand
                + (run.legacy() ? " shaftFeedback=off leftA=" + leftAmps + " rightA=" + rightAmps
                    : " shaftTps=" + sampledSpeed + " shaftTicks=" + ticks + " shaftDelta=" + rightDelta)
                + " feeder=" + feederCommand;
    }

    private static final double LEGACY_POWER = 0.95;
    private boolean feeding, requested;
    double battery = Double.NaN, leftAmps = Double.NaN, rightAmps = Double.NaN;
    int ticks;

    public ShooterSubsystem(HardwareMap map, boolean disabled) {
        this(
                motor(map, LEFT_NAME, LEFT_DIRECTION, disabled),
                motor(map, RIGHT_NAME, RIGHT_DIRECTION, disabled),
                motor(map, FEEDER_NAME, FEEDER_DIRECTION, disabled),
                ShaftController.configured(),
                () -> System.nanoTime() / 1000000,
                () -> voltage(map),
                disabled,
                VALIDATED,
                LEFT_MAX_AMPS,
                RIGHT_MAX_AMPS);
    }

    ShooterSubsystem(
            DcMotorEx left,
            DcMotorEx right,
            DcMotorEx feeder,
            ShaftController controller,
            LongSupplier clock,
            DoubleSupplier voltage,
            boolean disabled,
            boolean validated,
            double leftMax,
            double rightMax) {
        this.left = left;
        this.right = right;
        this.feeder = feeder;
        this.controller = controller;
        gate = new SpeedGate(controller.target);
        this.clock = clock;
        this.voltage = voltage;
        this.disabled = disabled;
        this.validated = validated;
        this.leftMax = leftMax;
        this.rightMax = rightMax;
        if (!disabled && (left == right || left == feeder || right == feeder))
            throw new IllegalArgumentException("Duplicate shooter ports");
    }

    private static DcMotorEx motor(
            HardwareMap map, String name, DcMotor.Direction dir, boolean optional) {
        DcMotorEx m = optional ? map.tryGet(DcMotorEx.class, name) : map.get(DcMotorEx.class, name);
        if (m != null) {
            m.setPower(0);
            m.setDirection(dir);
            m.setMode(RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(BRAKE);
        }
        return m;
    }

    private static boolean validLimit(double amps) {
        return Double.isNaN(amps) || (Double.isFinite(amps) && amps > 0);
    }

    public static boolean approved() {
        return VALIDATED
                && ShaftController.configured().valid(true)
                && validLimit(LEFT_MAX_AMPS)
                && validLimit(RIGHT_MAX_AMPS);
    }

    public void startLegacyAuto() {
        begin(Run.LEGACY_AUTO);
    }

    public void startRedDirectShoot() {
        begin(Run.RED_DIRECT);
    }

    public void startShootTaxi() {
        begin(Run.SHOOT_TAXI);
    }

    public void startLegacyTeleOp() {
        begin(Run.LEGACY_TELEOP);
    }

    public void start() {
        begin(Run.COMPETITION);
    }

    public void startSafeAuto() { start(); }

    // Only ShooterTuning uses the non-competition runs. It cannot set arbitrary powers.
    void begin(Run next) {
        try {
            stop();
            if (!gate.fault.isEmpty()) return;
            if (disabled
                    || next == Run.OFF
                    || !validLimit(leftMax)
                    || !validLimit(rightMax)
                    || next == Run.COMPETITION && !validated
                    || next.controlled() && !controller.valid(next == Run.COMPETITION)) {
                trip("Disabled or uncalibrated shaft control");
                return;
            }
            run = next;
            if (!readHardware(true)) return;
            if (next.legacy()) {
                setSharedPower(next == Run.SHOOT_TAXI ? 0.95
                        : next == Run.RED_DIRECT ? 0.90
                        : next == Run.LEGACY_AUTO ? AUTO_POWER : TELEOP_POWER);
                legacyStarted = clock.getAsLong();
                return;
            }
            double speed = right.getVelocity();
            sampledSpeed = speed;
            rightDelta = 0;
            ticks = acceptedTicks = right.getCurrentPosition();
            if (!Double.isFinite(speed)
                    || speed < (next == Run.COMPETITION ? -20 : 0)
                    || next.controlled() && speed > 1.15 * controller.target
                    || next != Run.COMPETITION && speed != 0) {
                trip("Unsafe starting shaft speed");
                return;
            }
            if (run.pulse()) {
                coasting = run == Run.LEFT_PULSE ? right : left;
                coasting.setZeroPowerBehavior(FLOAT);
                if (coasting.getZeroPowerBehavior() != FLOAT) {
                    trip("Idle motor cannot coast");
                    return;
                }
            }
            lastSample = clock.getAsLong();
            gate.start(lastSample, ticks, run.controlled(), run == Run.COMPETITION);
            if (!gate.fault.isEmpty()) {
                stop();
                return;
            }
            if (run == Run.LEFT_PULSE) left.setPower(PULSE_POWER);
            if (run == Run.RIGHT_PULSE) right.setPower(PULSE_POWER);
            if (run == Run.BASELINE) setSharedPower(BASELINE_POWER);
            // Same initial torque as Legacy, only from rest. SpeedGate bounds
            // this phase by RESPONSE_MS and monitors signed feedback from START.
            if (run == Run.COMPETITION && speed <= 20)
                setSharedPower(controller.breakaway(LEGACY_POWER));
        } catch (RuntimeException e) {
            trip("Shooter startup I/O: " + e);
            throw e;
        }
    }

    private static boolean channelOk(DcMotorEx m) {
        return m != null && m.isMotorEnabled() && m.getMode() == RUN_WITHOUT_ENCODER;
    }

    private boolean channelsOk() {
        return channelOk(left) && channelOk(right) && channelOk(feeder);
    }

    private static double current(DcMotorEx motor) {
        try {
            double value = motor.getCurrent(CurrentUnit.AMPS);
            return Double.isFinite(value) && value >= 0 ? value : Double.NaN;
        } catch (UnsupportedOperationException unsupported) {
            return Double.NaN;
        }
    }

    private static boolean exceeds(double value, double limit) {
        return !Double.isNaN(limit) && !(value <= limit);
    }

    private boolean readHardware(boolean initial) {
        if (!channelsOk()) {
            trip("Motor or feeder disabled / wrong mode");
            return false;
        }
        if (run.legacy() && (left.isOverCurrent() || right.isOverCurrent() || feeder.isOverCurrent())) {
            trip("Hub overcurrent on shooter or feeder");
            return false;
        }
        battery = voltage.getAsDouble();
        if (!ShaftController.validVoltage(battery)) {
            trip("Invalid battery voltage");
            return false;
        }
        long now = clock.getAsLong();
        if (initial
                || run != Run.COMPETITION
                || !Double.isNaN(leftMax)
                || !Double.isNaN(rightMax)
                || now - lastCurrent >= 200) {
            lastCurrent = now;
            leftAmps = current(left);
            rightAmps = current(right);
            if (exceeds(leftAmps, leftMax) || exceeds(rightAmps, rightMax)) {
                trip("Motor current unavailable or above limit");
                return false;
            }
        }
        return true;
    }

    private void setSharedPower(double power) {
        left.setPower(power);
        leftCommand = power;
        right.setPower(power);
        rightCommand = power;
    }

    public void update() {
        if (run == Run.OFF) return;
        try {
            long now = clock.getAsLong();
            if (run.legacy()) {
                readHardware(false);
                return;
            }
            if (!gate.fresh(now)) {
                trip("Feedback gap/clock");
                return;
            }
            if (now - lastSample < 15 || !readHardware(false)) return;
            double speed = right.getVelocity();
            sampledSpeed = speed;
            ticks = right.getCurrentPosition();
            rightDelta = ticks - acceptedTicks;
            now = clock.getAsLong();
            long interval = now - lastSample;
            lastSample = now; // Include the actual fault sample time in Main logs.
            gate.sample(now, speed, ticks);
            acceptedTicks = ticks;
            if (!gate.fault.isEmpty()) {
                stop();
                return;
            }
            if (!gate.ready && feeding) feed(false);
            if (run == Run.COMPETITION && !gate.responsive) {
                // Never drive through a moving shaft with contradictory counts.
                if (speed >= 100 && rightDelta <= 0) setSharedPower(0);
            } else if (run == Run.COMPETITION && rightDelta == 0) {
                // Skip the PI update on an isolated missing count.
                if (speed == 0) setSharedPower(0);
            } else if (run.controlled()) {
                setSharedPower(controller.step(interval, speed, battery, gate.responsive));
            }
        } catch (RuntimeException e) {
            trip("Shooter update: " + e);
            throw e;
        }
    }

    public boolean feed(boolean request) {
        try {
            requested = request;
            boolean regulatedRequest = request && run == Run.COMPETITION;
            if ((run.legacy() || regulatedRequest) && !channelsOk()
                    || regulatedRequest && !gate.fresh(clock.getAsLong())) {
                trip("Feed hardware or feedback lost");
                return false;
            }
            feeding = run.legacy() ? request && readyToFeed()
                    : run == Run.COMPETITION && gate.permit(request, clock.getAsLong());
            if (feeder != null) {
                feeder.setPower(feeding ? 1 : 0);
                feederCommand = feeding ? 1 : 0;
            }
            return feeding;
        } catch (RuntimeException e) {
            trip("Feeder I/O: " + e);
            throw e;
        }
    }

    // The torque test must start from rest. This never reads the left encoder.
    double rightSpeed() {
        return right.getVelocity();
    }

    int rightPosition() {
        return right.getCurrentPosition();
    }

    long now() {
        return clock.getAsLong();
    }

    long lastSampleMs() {
        return lastSample;
    }


    public void logTuningSample() {
        if (run.legacy()) {
            android.util.Log.i("ITOBOT_SHOOTER", "ms=" + clock.getAsLong() + " " + autoStatus()
                    + " ready=" + readyToFeed());
            return;
        }
        android.util.Log.i("ITOBOT_SHOOTER",
            String.format(java.util.Locale.US,
                "ms=%d run=%s target=%.2f actual=%.2f error=%.2f "
                + "power=%.5f ff=%.5f pi=%.5f voltage=%.3f "
                + "leftA=%.3f rightA=%.3f ready=%b recovering=%b "
                + "peak=%.2f readyMs=%d recoveryMs=%d fault=%s",
                lastSample, run, gate.target, gate.speed,
                gate.target - gate.speed,
                run == Run.BASELINE ? BASELINE_POWER :
                    run.pulse() ? PULSE_POWER : rightCommand,
                controller.feedforward, controller.correction,
                battery, leftAmps, rightAmps,
                gate.ready, gate.recovering,
                gate.peak, gate.readyMs, gate.recoveryMs,
                gate.fault) + " " + autoStatus());
    }

    public void show(Telemetry t) {
        if (run.legacy()) {
            t.addData("Open loop / feed ready", "%.2f / %b", rightCommand, readyToFeed());
            t.addData("Shooter amps L/R", "%.2f / %.2f", leftAmps, rightAmps);
            return;
        }
        t.addData(
                "Last shaft / target / error ticks/s",
                "%.1f / %.1f / %.1f",
                gate.speed,
                gate.target,
                gate.target - gate.speed);
        t.addData(
                "Right ticks / RPM (NaN if unknown)",
                "%d / %.1f",
                ticks,
                SpeedGate.flywheelRpm(gate.speed, RIGHT_TICKS_PER_FLYWHEEL_REV));
        t.addData(
                "Shared command / FF / PI",
                "%.4f / %.4f / %.4f",
                run == Run.BASELINE ? BASELINE_POWER : controller.power,
                controller.feedforward,
                controller.correction);
        t.addData("V / left A / right A", "%.2f / %.2f / %.2f", battery, leftAmps, rightAmps);
        t.addData(
                "Responsive / at speed / recovering",
                "%b / %b / %b",
                gate.responsive,
                gate.ready,
                gate.recovering);
        t.addData(
                "Peak ticks/s / ready / recovery ms",
                "%.1f / %d / %d",
                gate.peak,
                gate.readyMs,
                gate.recoveryMs);
        t.addData("Feed request / permitted", "%b / %b", requested, feeding);
        t.addData("Shaft fault", gate.fault);
    }

    public static double voltage(HardwareMap map) {
        double min = Double.POSITIVE_INFINITY;
        for (VoltageSensor sensor : map.voltageSensor) {
            double v = sensor.getVoltage();
            if (!ShaftController.validVoltage(v)) return Double.NaN;
            min = Math.min(min, v);
        }
        return Double.isFinite(min) ? min : Double.NaN;
    }

    private void trip(String why) {
        gate.fail(why);
        stop();
    }

    public void stop() {
        run = Run.OFF;
        requested = feeding = false;
        gate.stop();
        controller.reset();
        try {
            if (feeder != null) { feeder.setPower(0); feederCommand = 0; }
        } finally {
            try {
                if (left != null) { left.setPower(0); leftCommand = 0; }
            } finally {
                try {
                    if (right != null) { right.setPower(0); rightCommand = 0; }
                } finally {
                    if (coasting != null) {
                        coasting.setZeroPowerBehavior(BRAKE);
                        coasting = null;
                    }
                }
            }
        }
    }
}
