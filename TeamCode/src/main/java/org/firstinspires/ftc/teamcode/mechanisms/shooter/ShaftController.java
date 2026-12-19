package org.firstinspires.ftc.teamcode.mechanisms.shooter;

import static org.firstinspires.ftc.teamcode.config.RobotConfig.Shooter.*;

/** One PI loop in volts. The output is a normalized command shared by both motors. */
final class ShaftController {
    final double target;
    private final double kF, kP, kI, limit;
    private double ramp;
    double integralVolts, feedforward, correction, power;

    static ShaftController configured() {
        return new ShaftController(SHARED_TARGET_TPS, FEEDFORWARD, KP, KI, MAX_POWER);
    }

    ShaftController(double target, double kF, double kP, double kI, double limit) {
        this.target = target;
        this.kF = kF;
        this.kP = kP;
        this.kI = kI;
        this.limit = limit;
    }

    boolean valid(boolean competition) {
        return SpeedGate.validTarget(target)
                && Double.isFinite((kF + kP + kI) * target)
                && kF > 0
                && kP > 0
                && kI >= 0
                && (!competition || kI > 0)
                && limit > 0
                && limit <= 1;
    }

    // Plausibility limits from REV Expansion Hub input specifications, not battery acceptance.
    static boolean validVoltage(double v) {
        return v >= 8 && v <= 15;
    }

    void reset() {
        ramp = integralVolts = feedforward = correction = power = 0;
    }

    // Seed the PI output ceiling from the actual breakaway command.
    double breakaway(double duty) {
        power = Math.min(limit, duty);
        ramp = power / limit;
        return power;
    }

    double step(long elapsedMs, double tps, double volts, boolean responsive) {
        if (!valid(false)
                || !validVoltage(volts)
                || !Double.isFinite(tps)
                || tps < 0
                || elapsedMs <= 0
                || elapsedMs >= MAX_SAMPLE_GAP_MS)
            throw new IllegalArgumentException("Invalid shaft control sample");

        long dtMs = Math.min(50, elapsedMs);
        ramp = Math.min(1, ramp + (double) dtMs / RESPONSE_MS);
        // Unconfirmed motion here belongs only to unloaded tuning runs.
        if (!responsive) ramp = Math.min(ramp, PULSE_POWER / limit);
        double ceiling = limit * ramp * volts;
        double error = target - tps;
        double base = kF * target + kP * error;
        double raw = base + integralVolts;
        double delta = kI * error * dtMs / 1000;
        if (!Double.isFinite(raw) || !Double.isFinite(delta))
            throw new IllegalArgumentException("Invalid shaft control terms");

        // Integrate only toward the available voltage range, including the startup ramp.
        if (responsive && delta > 0 && raw < ceiling) integralVolts += Math.min(delta, ceiling - raw);
        if (responsive && delta < 0 && raw > 0) integralVolts += Math.max(delta, -raw);
        integralVolts = Math.max(-limit * volts, Math.min(limit * volts, integralVolts));
        feedforward = kF * target / volts;
        correction = (kP * error + integralVolts) / volts;
        power = Math.max(0, Math.min(limit * ramp, feedforward + correction));
        if (!Double.isFinite(power + feedforward + correction))
            throw new IllegalArgumentException("Non-finite shaft command");
        return power;
    }
}
