package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.auto.FlowerCycle.*;
import static org.firstinspires.ftc.teamcode.math.AngleMath.normalizeRadians;

import java.util.Arrays;
import org.firstinspires.ftc.teamcode.drive.AutoDrive;
import org.firstinspires.ftc.teamcode.drive.WheelSpeeds;

/** Dry candidate C only. Continuous encoder/IMU estimate in inches. */
final class FlowerPath {
    static final String[] NAMES = {"START_P1","TURN_P1","P1_P3","TURN_P3","P3_P4",
            "P4_P3","RETURN_TURN_P3","P3_P1","FINAL_TURN_P1"};
    private static final int[] POINT = {1,1,3,3,4,3,3,1,1};
    private static final int[] SIGN = {-1,0,1,0,1,-1,0,-1,0};
    private static final double DIAG = Math.atan2(Y[3]-Y[1],X[3]-X[1]);
    private static final double[] AXIS = {course(0),DIAG,DIAG,course(3),course(3),course(3),DIAG,DIAG,course(0)};
    private final int[] prior = new int[3], travel = new int[3];
    private final FlowerRest rest = new FlowerRest();
    final long start;
    long since;
    int index;
    double x=X[0], y=Y[0], heading=HOME, target, length;
    private double yaw, common;
    private long previous;
    private int direction;
    MotionPrimitive motion;
    WheelSpeeds wheels = WheelSpeeds.STOP;
    String reason = "", event = "";

    FlowerPath(long start) { this.start = since = start; }

    boolean done() { return !reason.isEmpty(); }
    String phase() { return NAMES[index]; }
    boolean pivot() { return SIGN[index] == 0; }
    void stop(String why) {
        wheels = WheelSpeeds.STOP;
        reason = why;
    }

    private void begin() {
        target = AXIS[index];
        length = 0;
        direction = SIGN[index];
        if (pivot()) {
            common = 0;
            Arrays.fill(travel,0);
            double angle = normalizeRadians(target-heading);
            double expected = normalizeRadians(target-AXIS[index-1]);
            if (Math.abs(angle-expected) > Math.toRadians(9)) { stop("Unexpected pivot"); return; }
            direction = angle > 0 ? 1 : -1;
            motion = new MotionPrimitive.Turn(Math.abs(angle));
            motion.allowScrub = true;
        } else {
            int p = POINT[index];
            double dx = X[p]-x, dy = Y[p]-y;
            length = Math.hypot(dx,dy);
            double bearing = Math.atan2(dy,dx)+(direction < 0 ? Math.PI : 0);
            if (Math.abs(normalizeRadians(bearing-target)) > Math.toRadians(8)) {
                stop("Unsafe line correction");
                return;
            }
            target = bearing;
            motion = new MotionPrimitive.Straight(length/IN_PER_TICK, cap());
        }
    }

    private double cap() {
        if (index == 4 || index == 5) return .35;
        return index == 3 || index == 6 ? .45 : .60;
    }

    private void localize(int[] ticks, double nextYaw) {
        if (previous != 0) {
            double dh = normalizeRadians(nextYaw-yaw);
            int fl=ticks[0]-prior[0], fr=ticks[1]-prior[1], rl=ticks[2]-prior[2];
            double ds = MotionPrimitive.forwardTicks(fl,fr,rl);
            if (pivot()) {
                // Front common component during scrub, as in DryRoute.
                ds = (fl+fr)/2.0;
                common += ds;
                for (int i=0; i<3; i++) {
                    travel[i] += Math.abs(ticks[i]-prior[i]);
                    if (travel[i] > 3000) stop("Pivot wheel travel");
                }
                if (Math.abs(common) > Math.min(180,40+.03*(travel[0]+travel[1])))
                    stop("Pivot drift");
            }
            ds *= IN_PER_TICK*EncoderPose.sinc(dh/2);
            x += ds*Math.cos(heading+dh/2);
            y += ds*Math.sin(heading+dh/2);
            heading += dh;
        }
        yaw = nextYaw;
        System.arraycopy(ticks,0,prior,0,3);
    }

    boolean clear() {
        // Full disk on diagonal and at pivots. At START and P4 use projected body.
        double r = Math.hypot(7.7911,8);
        double c = Math.abs(Math.cos(heading)), s = Math.abs(Math.sin(heading));
        double rx = 7.7911*c+8*s, ry = 7.7911*s+8*c;
        if (x+r >= 72 || Math.hypot(Math.max(0,47.27-x),Math.max(0,52.525-y)) <= r) return false;
        if (pivot()) return y > r && x-r > 6;
        if (index == 0) return y >= Y[0]-.01 && (y < Y[0]+.1 ? Math.abs(heading-HOME)<.005 : y>=ry);
        return y > r && x-rx > 6.5 && y+r < 138;
    }

    void step(long now, int[] ticks, double nextYaw, double rate, boolean abort) {
        if (done()) return;
        event = "";
        if (abort) { stop("B abort"); return; }
        if (now < start || now-start >= (TimedRoute.DEADLINE_MS-150)*MS) { stop("Deadline"); return; }
        if (now-since >= (pivot()?5000:4500)*MS) { stop("Phase timeout"); return; }
        try { rest.sample(now,ticks,nextYaw,rate,MotionPrimitive.PivotRest.powered(wheels)); }
        catch (IllegalStateException e) { stop(e.getMessage()); return; }
        localize(ticks,nextYaw);
        previous = now;
        if (done()) return;
        if (!clear()) { stop("Field clearance"); return; }
        if (motion == null) begin();
        if (done()) return;
        int request = motion.sign != 0 || motion.ready && rest.quiet ? direction : 0;
        wheels = motion.step(now,ticks,nextYaw,request);
        if (motion.done && !motion.settled) { stop(motion.state); return; }
        if (!pivot()) {
            double error = normalizeRadians((index == 0 && y < Y[0]+1 ? HOME : target)-heading);
            if (Math.abs(error)>Math.toRadians(9)) { stop("Heading limit"); return; }
            double f = (wheels.frontLeft+wheels.frontRight)/2;
            if (f != 0) {
                double limit = Math.min(.05,Math.abs(f)/3);
                double steer = Math.max(-limit,Math.min(limit,-.7*error));
                wheels = AutoDrive.mix(Math.copySign(Math.min(Math.abs(f),cap()-Math.abs(steer)),f),steer);
            }
        } else if (Math.abs(wheels.frontLeft)>cap()) {
            wheels = AutoDrive.mix(0,Math.copySign(cap(),wheels.frontLeft));
        }
        if (!motion.done || !rest.quiet) return;
        event = phase()+" durationMs="+(now-since)/MS+" "+status();
        int p = POINT[index];
        if (Math.hypot(x-X[p],y-Y[p]) > 1.75 || Math.abs(normalizeRadians(target-heading))>Math.toRadians(3)) {
            stop("Endpoint tolerance");
            return;
        }
        if (index == NAMES.length-1) { stop("Complete"); return; }
        index++;
        motion = null;
        since = now;
    }

    String status() {
        return " estimateIn="+x+","+y+" deg="+Math.toDegrees(heading)+" targetDeg="+Math.toDegrees(target)
                +" targetIn="+length+" signedIn="+(motion == null ? 0 : motion.position*IN_PER_TICK);
    }
}
