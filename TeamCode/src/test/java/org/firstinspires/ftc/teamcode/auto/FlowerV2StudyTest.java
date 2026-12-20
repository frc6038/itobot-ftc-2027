package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.auto.FlowerCycle.*;
import static org.firstinspires.ftc.teamcode.auto.TimedRoute.*;
import static org.junit.Assert.*;

import java.util.HashMap;
import java.util.Locale;
import java.util.Map;
import org.firstinspires.ftc.teamcode.drive.AutoDrive;
import org.firstinspires.ftc.teamcode.drive.WheelSpeeds;
import org.junit.Test;

/** Offline screening only. No OpMode, controller changes or hardware authorizations. */
public class FlowerV2StudyTest {
    private static final int STEP = 20;
    private static final double HALF_LENGTH = 7.7911, HALF_WIDTH = 8;
    private static final double RADIUS = Math.hypot(HALF_LENGTH, HALF_WIDTH);
    private static final int[] A = {0,1,2,3,4,3,2,1,0};
    private static final int[] B = {0,1,3,4,3,1,0};
    private static final int[] C = {0,1,3,4,3,1};

    private static double length(int a, int b) {
        return Math.hypot(X[b]-X[a], Y[b]-Y[a]);
    }

    private static double heading(int a, int b, boolean reverse) {
        return Math.toDegrees(Math.atan2(Y[b]-Y[a], X[b]-X[a])) + (reverse ? 180 : 0);
    }

    private static class Profile {
        int total, firstPower, peakAt, lastPower;
        double peak;

        void record(int ms, double power) {
            total = ms;
            if (power == 0) return;
            if (firstPower == 0) firstPower = ms;
            if (power > peak) {
                peak = power;
                peakAt = ms;
            }
            lastPower = ms;
        }
    }

    // Same 20 ms synthetic tank response as FlowerV1Test. Reset each independent
    // leg to ideal rest to estimate time, never to infer a valid return pose.
    private final Map<String, Profile> profiles = new HashMap<>();

    private Profile profile(boolean pivot, double demand, double cap) {
        String key = String.format(Locale.ROOT,"%s %.6f %.2f", pivot ? "pivot" : "line", demand, cap);
        if (profiles.containsKey(key)) return profiles.get(key);
        MotionPrimitive m = pivot ? new MotionPrimitive.Turn(Math.toRadians(Math.abs(demand)))
                : new MotionPrimitive.Straight(Math.abs(demand)/IN_PER_TICK,cap);
        m.allowScrub = pivot;
        Profile p = new Profile();
        double l = 0, r = 0, yaw = 0, velocity = 0;
        int[] ticks = new int[3];
        for (int ms=STEP; ms < (pivot ? 5000 : 4500); ms+=STEP) {
            WheelSpeeds w = m.step(ms*MS,ticks,yaw,m.ready ? (int)Math.signum(demand) : 0);
            if (pivot && Math.abs(w.frontLeft) > cap)
                w = AutoDrive.mix(0, Math.copySign(cap,w.frontLeft));
            AutoDrive.check(w);
            double power = Math.max(Math.abs(w.frontLeft),Math.abs(w.frontRight));
            assertTrue(power <= cap + 1e-9);
            p.record(ms,power);
            if (m.done) break;
            velocity += .22*((w.frontLeft+w.frontRight)*16-velocity);
            l += velocity + (w.frontLeft-w.frontRight)*16;
            r += velocity + (w.frontRight-w.frontLeft)*16;
            ticks[0] = ticks[2] = (int)Math.round(l);
            ticks[1] = (int)Math.round(r);
            yaw += (w.frontRight-w.frontLeft)*.03;
        }
        assertTrue(key+" "+m.state, m.done && m.settled);
        System.out.println("PROFILE "+key+" first/peak/last/end ms "+p.firstPower+"/"+p.peakAt
                +"/"+p.lastPower+"/"+p.total);
        profiles.put(key,p);
        return p;
    }

    // Sensitivity check, not a measured V2 pivot. Interpolate observed powered spans
    // in docs/timed-auto.md (SAFE A), then add only two minimum 250 ms rest windows.
    private static double hubPivotMs(double degrees) {
        if (degrees < 1) return 0;
        if (degrees <= 61.16)
            return 500 + 2263 + (degrees-35.60)*(2898-2263)/(61.16-35.60);
        return 500 + 2898 + (degrees-61.16)*(5740-2898)/(180-61.16);
    }

    private static class Result {
        String signs = "";
        double inches, degrees, hubTurns, hubLines;
        int lines, turns, entry, rise, coast, violations;

        // First valid aligned image, no retries. Both 400 ms waits are V1 fixture values.
        int aligned() { return SPINUP_MS + FEED_MS + lines + turns + 400 + 160 + 400 + STEP; }
        long feed(int overlap) {
            return Math.max(0, Math.min(FEED_MS,DEADLINE_MS-250-aligned()-SPINUP_MS+overlap));
        }

        void add(Profile p, boolean pivot) {
            if (pivot) turns += p.total;
            else lines += p.total;
            entry += p.firstPower;
            rise += p.peakAt-p.firstPower;
            coast += p.total-p.lastPower-STEP;
        }

        void report(String label) {
            System.out.printf(Locale.ROOT,
                    "ROUTE %s %s %.5f in %.5f deg line=%d turn=%d hubTurns=%.0f entry=%d rise=%d coast=%d "
                    +"aligned=%d serial=%d feed=%d/%d angleVetoes=%d%n",
                    label,signs,inches,degrees,lines,turns,hubTurns,entry,rise,coast,
                    aligned(),aligned()+SPINUP_MS,feed(0),feed(SPINUP_MS),violations);
        }
    }

    private Result evaluate(int[] path, int mask) {
        Result result = new Result();
        double previous = Math.toDegrees(HOME);
        for (int i=0; i<path.length; i++) {
            int from = path[i];
            boolean shot = i == path.length-1;
            boolean reverse = (mask & (1<<i)) != 0;
            double target;
            if (shot) {
                // Rear shooter. P1 uses the nominal SAFE AUTO shooting axis.
                target = Math.toDegrees(from == 1 ? course(0) : HOME);
            } else {
                int to = path[i+1];
                if (to == 4 && reverse || from == 4 && !reverse) return null;
                target = heading(from,to,reverse);
                result.signs += reverse ? "R" : "F";
                double in = length(from,to);
                result.inches += in;
                boolean flower = from == 4 || to == 4;
                Profile line = profile(false,reverse ? -in : in, flower ? .35 : .60);
                result.add(line,false);
                // Use SAFE A first-pass reverse measurements only inside their tick range.
                // Keep the synthetic leg where direction, length or cap has no such proxy.
                double ticks = in/IN_PER_TICK;
                if (reverse && !flower && ticks >= 987.5 && ticks <= 2054.75) {
                    double powered = 1393 + (ticks-987.5)*(2244-1393)/(2054.75-987.5);
                    result.hubLines += 250 + powered + 400 + 250;
                } else result.hubLines += line.total;
            }
            double turn = Math.IEEEremainder(target-previous,360);
            double angle = Math.abs(turn);
            result.degrees += angle;
            if (angle >= 1) {
                // Wall-contact START cannot support a half-turn in either direction.
                if (from == 0) return null;
                if (angle < 70 || angle > 110) result.violations++;
                result.add(profile(true,turn,.60),true);
                result.hubTurns += hubPivotMs(angle);
            }
            previous = target;
        }
        return result;
    }

    private Result fastest(String name, int[] path, int expectedCount) {
        Result best = null;
        double minHub = Double.POSITIVE_INFINITY;
        int count = 0;
        for (int mask=0; mask < (1<<(path.length-1)); mask++) {
            Result r = evaluate(path,mask);
            if (r == null) continue;
            count++;
            minHub = Math.min(minHub,r.hubTurns);
            if (best == null || r.turns < best.turns || r.turns == best.turns && r.degrees < best.degrees)
                best = r;
        }
        assertEquals(expectedCount,count);
        assertNotNull(best);
        best.report(name);
        System.out.printf(Locale.ROOT,"BEST %s mixed lines=%.1f pivots=%.1f aligned=%.1f ms%n",
                name,best.hubLines,minHub,best.aligned()-best.lines-best.turns+best.hubLines+minHub);
        assertEquals(minHub,best.hubTurns,1e-6);
        return best;
    }

    @Test public void allOrientationsIncludingFinalShootingPivot() {
        Result original = evaluate(A,1 | 1<<4 | 1<<5 | 1<<6);
        original.report("V1");
        assertEquals("RFFFRRRF",original.signs);
        Result a = fastest("A",A,16);
        Result b = fastest("B",B,4);
        Result c = fastest("C",C,4);
        assertEquals("RRRFRFFF",a.signs);
        assertEquals("RFFRRF",b.signs);
        assertEquals("RFFRR",c.signs);
        assertEquals(163.156039,a.inches,1e-6);
        assertEquals(138.736543,b.inches,1e-6);
        assertEquals(117.418919,c.inches,1e-6);
        assertEquals(0,a.violations);
        assertEquals(4,b.violations);
        assertEquals(4,c.violations);
        for (Result r : new Result[]{original,a,b,c}) {
            assertEquals(0,r.feed(0));
            assertEquals(0,r.feed(SPINUP_MS));
        }
        assertTrue(c.aligned() < b.aligned() && b.aligned() < a.aligned());
        // Even ignoring lift, prime, vision and second spin-up, no budget remains.
        assertTrue(SPINUP_MS + FEED_MS + c.lines + c.turns > DEADLINE_MS);
        assertTrue(SPINUP_MS + FEED_MS + c.hubLines + c.hubTurns > DEADLINE_MS);
        assertTrue(c.entry + c.coast > 7000);
        assertFalse(new Acceptance().fourPieceLimit);
        assertFalse(new Acceptance().concurrentSpin);
        assertFalse(new Acceptance().block().isEmpty());
    }

    @Test public void diagonalAndPivotsAreClearForBodyOnly() {
        // The whole swept rectangle is in a radius-R capsule about the centerline.
        // Project the HIVE frame's nearest corner onto the infinite diagonal.
        double dx = X[3]-X[1], dy = Y[3]-Y[1], d = length(1,3);
        double min = Double.POSITIVE_INFINITY;
        for (double x : new double[]{47.27,96.73})
            for (double y : new double[]{52.525,91.475})
                min = Math.min(min,(dy*(x-X[1])-dx*(y-Y[1]))/d);
        assertEquals(13.44874018,min,1e-8);
        assertTrue(min > RADIUS);
        // X and Y extrema also exclude all four perimeter FLOWER boxes and walls.
        assertTrue(X[3]-RADIUS > 6 && X[1]+RADIUS < 72);
        assertTrue(Y[1]-RADIUS > 6 && Y[3]+RADIUS < 138);
        assertEquals(2.11792909,72-X[1]-RADIUS,1e-8);
        assertTrue(Y[1]+RADIUS < 52.525);
        assertFalse(new Acceptance().sweptClear);
        // START is tangent at 270 degrees. Holding the exact line heading at the
        // wall would clip it. The reverse orientation has the same projection.
        double h = course(0);
        assertEquals(-.07802114,Y[0]-HALF_LENGTH*Math.abs(Math.sin(h))
                -HALF_WIDTH*Math.abs(Math.cos(h)),1e-8);
    }
}
