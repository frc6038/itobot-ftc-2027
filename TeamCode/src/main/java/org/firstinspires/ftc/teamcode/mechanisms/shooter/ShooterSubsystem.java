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
    public final SpeedGate gate;
    private boolean running, requested, feeding;
    private long lastSample, lastVoltage;
    private double battery;
    private String pid = "";

    public ShooterSubsystem(HardwareMap map, boolean disabled) {
        this.map = map;
        gate = new SpeedGate(LEFT_TPS, RIGHT_TPS);
        feeder = motor(FEEDER_NAME, FEEDER_DIRECTION, disabled);
        left = motor(LEFT_NAME, LEFT_DIRECTION, disabled);
        right = motor(RIGHT_NAME, RIGHT_DIRECTION, disabled);
        if (!disabled) {
            configure(left, LEFT_PIDF);
            configure(right, RIGHT_PIDF);
            pid =
                    left.getPIDFCoefficients(RUN_USING_ENCODER)
                            + " / "
                            + right.getPIDFCoefficients(RUN_USING_ENCODER);
        }
    }

    ShooterSubsystem(DcMotorEx left, DcMotorEx right, DcMotorEx feeder, SpeedGate gate) {
        this.left = left;
        this.right = right;
        this.feeder = feeder;
        this.gate = gate;
        this.map = null;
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

    public void start() {
        if (VALIDATED) trial();
        else gate.fail("Targets not validated");
    }

    void trial() {
        gate.start(
                System.nanoTime() / 1000000, left.getCurrentPosition(), right.getCurrentPosition());
        if (!gate.fault.isEmpty()) return;
        running = true;
        lastSample = 0;
        try {
            left.setVelocity(gate.leftTarget);
            right.setVelocity(gate.rightTarget);
        } catch (RuntimeException e) {
            stop();
            throw e;
        }
    }

    public void update() {
        if (!running) return;
        try {
            long now = System.nanoTime() / 1000000;
            if (lastSample != 0 && now - lastSample < 15) return;
            lastSample = now;
            if (!left.isMotorEnabled() || !right.isMotorEnabled()) gate.fail("Motor disabled");
            gate.sample(
                    System.nanoTime() / 1000000,
                    left.getVelocity(),
                    right.getVelocity(),
                    left.getCurrentPosition(),
                    right.getCurrentPosition());
            if (!gate.fault.isEmpty()) stop();
            else if (!gate.ready) feed(false);
        } catch (RuntimeException e) {
            stop();
            throw e;
        }
    }

    public void feed(boolean request) {
        requested = request;
        feeding = running && gate.permit(request);
        if (feeder != null) feeder.setPower(feeding ? 1 : 0);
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

    public void stop() {
        running = false;
        gate.stop();
        try {
            feed(false);
        } finally {
            try {
                if (left != null) left.setPower(0);
            } finally {
                if (right != null) right.setPower(0);
            }
        }
    }
}
