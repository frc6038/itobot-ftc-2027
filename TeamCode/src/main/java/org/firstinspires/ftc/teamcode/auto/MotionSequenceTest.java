package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.control.RevImuHeadingSource;
import org.firstinspires.ftc.teamcode.drive.RevMecanumDriveIO;
import org.firstinspires.ftc.teamcode.drive.WheelSpeeds;

import java.util.Locale;

@Autonomous(name = "ITOBOT: Motion Sequence Test", group = "Diagnostics")
public final class MotionSequenceTest extends OpMode {
    private final MotionSequence.Scenario[] choices = MotionSequence.Scenario.values();
    private int selected;
    private boolean pressed;
    private MotionSequence sequence;
    private RevMecanumDriveIO drive;
    private RevImuHeadingSource imu;
    private DriveSnapshot snapshot;
    private AutoSession session;
    private long report;

    public void init() {
        session = AutoSession.open(this);
        drive = new RevMecanumDriveIO(hardwareMap);
        imu = new RevImuHeadingSource(hardwareMap);
        init_loop();
    }

    public void init_loop() {
        boolean left = gamepad1.dpad_left, right = gamepad1.dpad_right;
        if (!pressed && left != right)
            selected = (selected + (left ? choices.length - 1 : 1)) % choices.length;
        pressed = left || right;
        telemetry.addData("INIT D-pad left/right", choices[selected]);
        telemetry.addLine("Clear route. After START release LB+RB+A until Ready, then hold all three. B aborts.");
    }

    public void start() {
        sequence = new MotionSequence(choices[selected]);
        snapshot = new DriveSnapshot(hardwareMap, 3);
    }

    private boolean held() {
        return gamepad1.left_bumper && gamepad1.right_bumper && gamepad1.a;
    }

    private boolean cancelled() {
        return gamepad1.b || sequence.active && !held();
    }

    public void loop() {
        if (sequence.done) return;
        try {
            if (cancelled()) {
                finish("Operator abort");
                return;
            }
            double yaw = imu.checkedHeadingRadians(System.nanoTime());
            int[] ticks = snapshot.read(drive);
            long now = System.nanoTime();
            boolean clear = !gamepad1.left_bumper && !gamepad1.right_bumper && !gamepad1.a;
            String previous = sequence.motion.state;
            WheelSpeeds output = sequence.step(now, ticks, yaw, clear, held(), gamepad1.b);
            if (sequence.done || cancelled()) {
                finish(sequence.done ? sequence.motion.state : "Operator abort");
                return;
            }
            drive.setAutonomousWheelSpeeds(output);
            if (drive.forwardLimited() || drive.forwardUnobserved()) {
                finish("Front guard");
                return;
            }
            session.sample(sequence.leg() + "/" + sequence.motion.state, now, ticks, yaw,
                    imu.yawRateRadiansPerSecond(), output, output, "");
            if (!previous.equals(sequence.motion.state) || now - report >= 50_000_000L) {
                status(output);
                report = now;
            }
        } catch (RuntimeException e) {
            finish(e.toString());
            throw e;
        }
    }

    private void status(WheelSpeeds output) {
        MotionPrimitive m = sequence.motion;
        MotionSequence.Leg leg = sequence.leg();
        boolean straight = leg.radians == 0;
        double target = leg.sign * (straight ? MotionPrimitive.Straight.TARGET : leg.radians);
        double actual = straight ? m.position : m.turn;
        String msg = String.format(Locale.US,
                "ns=%d scenario=%s leg=%d/%d primitive=%s unit=%s target=%.5f actual=%.5f"
                        + " error=%.5f headingErrorRad=%.5f rateRadS=%.4f tps=%.2f travel=%d,%d,%d"
                        + " left=%.4f right=%.4f state=%s",
                System.nanoTime(), sequence.scenario, sequence.index + 1, sequence.scenario.legs.length,
                leg, straight ? "ticks" : "rad", target, actual, target - actual,
                leg.sign * leg.radians - m.turn, m.angularRate, m.speed,
                m.travel[0], m.travel[1], m.travel[2],
                output.frontLeft, output.frontRight, m.state);
        if (m instanceof MotionPrimitive.Turn) {
            MotionPrimitive.Turn turn = (MotionPrimitive.Turn) m;
            msg += String.format(Locale.US,
                    " demandRadS=%.4f remainingRad=%.5f power=%.4f startup=%s recovery=%s"
                            + " flMinusRl=%d sinceCheck=%d,%d,%d",
                    leg.sign * turn.demand, turn.angle - leg.sign * turn.turn,
                    Math.abs(output.frontLeft), turn.watchdog(), turn.recovery,
                    m.travel[0] - m.travel[2], m.travel[0] - m.checkpoint[0],
                    m.travel[1] - m.checkpoint[1], m.travel[2] - m.checkpoint[2]);
            telemetry.addData("FL - RL ticks / recovery", "%d %s",
                    m.travel[0] - m.travel[2], turn.recovery);
            telemetry.addData("Turn watchdog", turn.watchdog());
        }
        if (sequence.done) session.finish(msg);
        RobotLog.ii("ITOBOT_ODOMETRY", "MotionSequence " + msg);
        telemetry.addData("Scenario / step", "%s %d %s", sequence.scenario, sequence.index + 1, leg);
        telemetry.addData("Target / actual", "%.2f %.2f %s", target, actual, straight ? "ticks" : "rad");
        telemetry.addData("State", m.state);
        telemetry.update();
    }

    private void finish(String reason) {
        if (!sequence.done) sequence.abort(reason);
        stop();
        status(WheelSpeeds.STOP);
        requestOpModeStop();
    }

    public void stop() {
        try {
            if (drive != null) drive.stop();
        } finally {
            if (snapshot != null) snapshot.close();
        }
        if (sequence == null && session != null) session.finish("FTC STOP before start");
        if (sequence != null && !sequence.done) {
            sequence.abort("FTC STOP");
            status(WheelSpeeds.STOP);
        }
    }
}
