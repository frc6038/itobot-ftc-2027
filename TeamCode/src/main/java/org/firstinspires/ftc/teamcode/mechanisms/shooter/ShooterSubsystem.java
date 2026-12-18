package org.firstinspires.ftc.teamcode.mechanisms.shooter;

import static com.qualcomm.robotcore.hardware.DcMotor.RunMode.*;

import static org.firstinspires.ftc.teamcode.config.RobotConfig.Shooter.*;

import com.qualcomm.robotcore.hardware.*;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/** Single owner of Expansion Hub ports 1..3. */
public final class ShooterSubsystem {
    final DcMotorEx left, right;
    private final DcMotorEx feeder;
    private final HardwareMap map;
    private final boolean disabled;
    private final java.util.function.LongSupplier clock;
    public final SpeedGate gate;
    private boolean running, requested, feeding;
    private long lastSample, lastVoltage;
    private double battery;
    private String pid = "";

    private boolean readController() {
        PIDFCoefficients l = left.getPIDFCoefficients(RUN_USING_ENCODER);
        PIDFCoefficients r = right.getPIDFCoefficients(RUN_USING_ENCODER);
        pid = l + " / " + r;
        return usable(l) && usable(r);
    }

    static boolean usable(PIDFCoefficients p) {
        return p != null
                && p.algorithm == MotorControlAlgorithm.PIDF
                && Double.isFinite(p.p + p.i + p.d + p.f)
                && p.p >= 0
                && p.i >= 0
                && p.d >= 0
                && p.f >= 0
                && (p.p > 0 || p.i > 0);
    }

    public ShooterSubsystem(HardwareMap map, boolean disabled) {
        this.map = map;
        this.clock = () -> System.nanoTime() / 1000000;
        this.disabled = disabled;
        gate = new SpeedGate(LEFT_TPS, RIGHT_TPS);
        feeder = motor(FEEDER_NAME, FEEDER_DIRECTION, disabled);
        left = motor(LEFT_NAME, LEFT_DIRECTION, disabled);
        right = motor(RIGHT_NAME, RIGHT_DIRECTION, disabled);
        if (!disabled) {
            if (left == right || left == feeder || right == feeder)
                throw new IllegalArgumentException("Duplicate shooter ports");
            configure(left, LEFT_PIDF);
            configure(right, RIGHT_PIDF);
            readController();
        }
    }

    ShooterSubsystem(
            DcMotorEx left,
            DcMotorEx right,
            DcMotorEx feeder,
            SpeedGate gate,
            java.util.function.LongSupplier clock,
            boolean disabled) {
        this.clock = clock;
        this.left = left;
        this.right = right;
        this.feeder = feeder;
        this.gate = gate;
        this.map = null;
        this.disabled = disabled;
    }

    private DcMotorEx motor(String name, DcMotor.Direction dir, boolean optional) {
        DcMotorEx m = optional ? map.tryGet(DcMotorEx.class, name) : map.get(DcMotorEx.class, name);
        if (m != null) {
            m.setPower(0);
            m.setDirection(dir);
            m.setMode(RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        return m;
    }

    private static void configure(DcMotorEx m, double[] gains) {
        m.setMode(RUN_USING_ENCODER);
        if (gains != null) {
            if (gains.length != 4) throw new IllegalArgumentException("P I D F");
            for (double k : gains)
                if (!Double.isFinite(k) || k < 0) throw new IllegalArgumentException("PIDF");
            m.setVelocityPIDFCoefficients(gains[0], gains[1], gains[2], gains[3]);
        }
    }

    public static boolean approved() {
        return VALIDATED && SpeedGate.validTarget(LEFT_TPS) && SpeedGate.validTarget(RIGHT_TPS);
    }

    public void start() {
        if (approved()) trial();
        else gate.fail("Targets not validated");
    }

    private boolean velocityMode() {
        return left.getMode() == RUN_USING_ENCODER && right.getMode() == RUN_USING_ENCODER;
    }

    void trial() {
        if (disabled) {
            gate.fail("Disabled profile");
            return;
        }
        try {
            if (!readController()) {
                gate.fail("Check native velocity PIDF readback");
                stop();
                return;
            }
            if (!velocityMode()) {
                gate.fail("Expected RUN_USING_ENCODER");
                stop();
                return;
            }
            gate.start(clock.getAsLong(), left.getCurrentPosition(), right.getCurrentPosition());
            if (!gate.fault.isEmpty()) {
                stop();
                return;
            }
            running = true;
            lastSample = 0;
            left.setVelocity(gate.leftTarget);
            right.setVelocity(gate.rightTarget);
        } catch (RuntimeException e) {
            gate.fail("Shooter I/O: " + e);
            stop();
            throw e;
        }
    }

    public void update() {
        if (!running) return;
        try {
            long now = clock.getAsLong();
            if (lastSample != 0 && now - lastSample < 15) return;
            lastSample = now;
            if (!velocityMode()) gate.fail("Velocity mode lost");
            else if (!left.isMotorEnabled() || !right.isMotorEnabled()) gate.fail("Motor disabled");
            else if (!feeder.isMotorEnabled() || feeder.getMode() != RUN_WITHOUT_ENCODER)
                gate.fail("Feeder disabled or mode lost");
            else {
                double l = left.getVelocity(), r = right.getVelocity();
                int lp = left.getCurrentPosition(), rp = right.getCurrentPosition();
                gate.sample(clock.getAsLong(), l, r, lp, rp);
            }
            if (!gate.fault.isEmpty()) stop();
            else if (!gate.ready) feed(false);
        } catch (RuntimeException e) {
            gate.fail("Shooter I/O: " + e);
            stop();
            throw e;
        }
    }

    public boolean feed(boolean request) {
        requested = request;
        feeding =
                !disabled
                        && running
                        && gate.permit(request)
                        && gate.feedbackFresh(clock.getAsLong());
        if (feeder != null) feeder.setPower(feeding ? 1 : 0);
        return feeding;
    }

    public void show(Telemetry t) {
        t.addData("L/R target ticks/s", "%.1f / %.1f", LEFT_TPS, RIGHT_TPS);
        t.addData("Actual ticks/s", "%.1f / %.1f", gate.left, gate.right);
        t.addData("Error ticks/s", "%.1f / %.1f", LEFT_TPS - gate.left, RIGHT_TPS - gate.right);
        t.addData(
                "Responsive / ready / recovering",
                "%b / %b / %b",
                gate.responsive,
                gate.ready,
                gate.recovering);
        t.addData("Feed request / permitted", "%b / %b", requested, feeding);
        t.addData("Velocity fault", gate.fault);

        t.addData(
                "Peak ticks/s L/R / ready / recovery ms",
                "%.1f %.1f / %d / %d",
                gate.peakL,
                gate.peakR,
                gate.readyMs,
                gate.recoveryMs);
        showController(t);
    }

    void showController(Telemetry t) {
        t.addData("PIDF L/R", pid);
        long now = System.nanoTime();
        if (lastVoltage == 0 || now - lastVoltage > 250000000L) {
            battery = voltage(map);
            lastVoltage = now;
        }
        t.addData("Battery V", battery);
    }

    public static double voltage(HardwareMap map) {
        double v = Double.POSITIVE_INFINITY;
        for (VoltageSensor s : map.voltageSensor) {
            double x = s.getVoltage();
            if (x > 0) v = Math.min(x, v);
        }
        return Double.isFinite(v) ? v : Double.NaN;
    }

    // Lynx caches setPower separately from raw setVelocity. Explicitly cancel a live
    // velocity target even on a same-loop STOP. Never switch a disabled motor into velocity mode.
    private static void zero(DcMotorEx motor, boolean velocityActive) {
        if (motor == null) return;
        try {
            if (velocityActive) motor.setVelocity(0);
        } finally {
            motor.setPower(0);
        }
    }

    public void stop() {
        boolean velocityActive = running;
        running = false;
        gate.stop();
        try {
            feed(false);
        } finally {
            try {
                zero(left, velocityActive);
            } finally {
                zero(right, velocityActive);
            }
        }
    }
}
