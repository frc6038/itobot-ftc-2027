package org.firstinspires.ftc.teamcode.auto;

import org.firstinspires.ftc.teamcode.drive.WheelSpeeds;

/** A sequence owns one deadman hold. Each leg acquires its own stationary origin. */
final class MotionSequence {
    enum Leg {
        FORWARD(1, 0), REVERSE(-1, 0),
        LEFT_90(1, 90), RIGHT_90(-1, 90), LEFT_180(1, 180), RIGHT_180(-1, 180);

        final int sign;
        final double radians;

        Leg(int sign, int degrees) {
            this.sign = sign;
            radians = Math.toRadians(degrees);
        }

        MotionPrimitive create() {
            return radians == 0 ? new MotionPrimitive.Straight() : new MotionPrimitive.Turn(radians);
        }
    }

    enum Scenario {
        FORWARD_400(Leg.FORWARD), REVERSE_400(Leg.REVERSE),
        LEFT_90(Leg.LEFT_90), RIGHT_90(Leg.RIGHT_90),
        LEFT_180(Leg.LEFT_180), RIGHT_180(Leg.RIGHT_180),
        CORNER(Leg.FORWARD, Leg.LEFT_90, Leg.FORWARD),
        SQUARE(Leg.FORWARD, Leg.LEFT_90, Leg.FORWARD, Leg.LEFT_90,
                Leg.FORWARD, Leg.LEFT_90, Leg.FORWARD, Leg.LEFT_90);

        final Leg[] legs;

        Scenario(Leg... legs) {
            this.legs = legs;
        }
    }

    final Scenario scenario;
    MotionPrimitive motion;
    int index;
    boolean released, active, done;
    private long start;

    MotionSequence(Scenario scenario) {
        this.scenario = scenario;
        motion = leg().create();
    }

    Leg leg() {
        return scenario.legs[index];
    }

    WheelSpeeds abort(String reason) {
        done = true;
        return motion.end(reason);
    }

    WheelSpeeds step(long now, int[] ticks, double yaw, boolean clear, boolean held, boolean abort) {
        if (done) return WheelSpeeds.STOP;
        if (abort || active && !held) return abort("Operator abort");
        if (active && now - start >= 29_000_000_000L) return abort("Sequence timeout");
        if (motion.settled) {
            index++;
            motion = leg().create();
        }
        if (!active) {
            if (clear && motion.ready) released = true;
            if (released && held) {
                active = true;
                start = now;
            }
        }
        int request = active && motion.ready ? leg().sign : 0;
        WheelSpeeds output = motion.step(now, ticks, yaw, request);
        if (motion.done) {
            done = !motion.settled || index == scenario.legs.length - 1;
        } else if (motion.sign == 0) {
            if (!motion.ready) released = false;
            motion.state = active ? "Checking standstill"
                    : released ? "Ready: hold LB+RB+A" : "Release LB+RB+A and wait still";
        }
        return output;
    }
}
