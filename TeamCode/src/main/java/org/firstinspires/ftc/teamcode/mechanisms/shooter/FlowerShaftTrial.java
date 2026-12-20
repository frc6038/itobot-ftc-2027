package org.firstinspires.ftc.teamcode.mechanisms.shooter;

import static org.firstinspires.ftc.teamcode.config.RobotConfig.Shooter.*;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import java.util.function.DoubleSupplier;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

/** Single stationary diagnostic trial. Only full-duration feed is available. */
public final class FlowerShaftTrial {
    private final DcMotorEx left, right, feeder;
    private final DoubleSupplier voltage;
    private final SpeedGate gate = new SpeedGate(SHARED_TARGET_TPS);
    private long started, last, stable = -1;
    private double min, max;
    public long readyMs = -1;
    public boolean feeding;
    private boolean active;
    public double speed, volts;
    public int ticks;

    public FlowerShaftTrial(HardwareMap map) {
        this(map.get(DcMotorEx.class, LEFT_NAME), map.get(DcMotorEx.class, RIGHT_NAME),
                map.get(DcMotorEx.class, FEEDER_NAME), () -> ShooterSubsystem.voltage(map));
        left.setDirection(LEFT_DIRECTION);
        right.setDirection(RIGHT_DIRECTION);
        feeder.setDirection(FEEDER_DIRECTION);
        for (DcMotorEx m : new DcMotorEx[]{left,right,feeder}) {
            m.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        }
    }

    FlowerShaftTrial(DcMotorEx left, DcMotorEx right, DcMotorEx feeder, DoubleSupplier voltage) {
        this.left = left;
        this.right = right;
        this.feeder = feeder;
        this.voltage = voltage;
        stop();
        if (left == right || left == feeder || right == feeder) throw new IllegalArgumentException("Duplicate motor");
    }

    private void check(DcMotorEx m, double limit) {
        if (!m.isMotorEnabled() || m.getMode() != DcMotorEx.RunMode.RUN_WITHOUT_ENCODER
                || m.isOverCurrent() || !Double.isNaN(limit) && !(m.getCurrent(CurrentUnit.AMPS) <= limit))
            throw new IllegalStateException("Shooter/feeder fault");
    }

    public void read() {
        check(left, LEFT_MAX_AMPS);
        check(right, RIGHT_MAX_AMPS);
        check(feeder, Double.NaN);
        volts = voltage.getAsDouble();
        speed = right.getVelocity();
        ticks = right.getCurrentPosition();
        if (!ShaftController.validVoltage(volts) || !Double.isFinite(speed) || speed > 1.15*SHARED_TARGET_TPS)
            throw new IllegalStateException("Shaft speed or battery fault");
    }

    public void start(boolean full) {
        if (speed != 0 || active) throw new IllegalStateException("Shaft not at rest");
        left.setPower(full ? 1 : .90);
        right.setPower(full ? 1 : .90);
        active = true;
    }

    public void written(long ms) {
        started = last = ms;
        gate.start(ms,ticks,false);
    }

    /** Call after read(). Any exception is terminal and the owner stops all channels. */
    public void sample(long ms) {
        if (!active || ms < last || ms-last >= 100) throw new IllegalStateException("Shaft sample gap");
        if (ms-last < 15) return;
        last = ms;
        gate.sample(ms,speed,ticks);
        if (!gate.fault.isEmpty()) throw new IllegalStateException(gate.fault);
        if (!gate.responsive || speed < SHARED_TARGET_TPS*(1-TOLERANCE)) {
            stable = -1;
            return;
        }
        if (stable < 0 || Math.max(max,speed) > Math.min(min,speed)*(1+2*TOLERANCE)) {
            stable = ms;
            min = max = speed;
        }
        min = Math.min(min,speed);
        max = Math.max(max,speed);
        if (readyMs < 0 && ms-stable >= SETTLE_MS) readyMs = ms-started;
    }

    public void beginFeed(long ms) {
        if (!active || feeding || ms-started < 3000 || ms != last || stable < 0
                || ms-stable < SETTLE_MS || !gate.fresh(ms) || !gate.responsive)
            throw new IllegalStateException("Feed interlock");
        feeder.setPower(1);
        feeding = true;
    }

    public boolean canFeed(long ms) {
        return ms == last && stable >= 0 && ms-stable >= SETTLE_MS && ms-started >= 3000;
    }

    public void stop() {
        active = feeding = false;
        gate.stop();
        try { feeder.setPower(0); }
        finally {
            try { left.setPower(0); }
            finally { right.setPower(0); }
        }
    }
}
