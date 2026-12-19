package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.Path;

/**
 * Cache Pedro geometry once per leg. SI coordinates, no holonomic vectors or heading interpolation.
 */
final class PedroBridge {
    private static final int N = 96;
    private final double[] x = new double[N + 1], y = new double[N + 1], s = new double[N + 1];
    private int closest;
    double distance, targetX, targetY, crossTrack;
    final double length;

    PedroBridge(Path path) {
        for (int i = 0; i <= N; i++) {
            Pose point = path.getPoint((double) i / N);
            x[i] = point.getX() * Route.IN;
            y[i] = point.getY() * Route.IN;
            if (i > 0) {
                s[i] = s[i - 1] + Math.hypot(x[i] - x[i - 1], y[i] - y[i - 1]);
                if (!Double.isFinite(s[i]) || s[i] <= s[i - 1])
                    throw new IllegalArgumentException("Degenerate path");
            }
        }
        length = s[N];
    }

    double endDistance(double px, double py) {
        return Math.hypot(px - x[N], py - y[N]);
    }

    void project(double px, double py, double lookahead) {
        int end = Math.min(N, closest + 16), index = closest;
        double best = Double.POSITIVE_INFINITY, along = distance;
        for (int i = closest; i < end; i++) {
            double dx = x[i + 1] - x[i], dy = y[i + 1] - y[i], ds = s[i + 1] - s[i];
            double u = Math.min(1, Math.max(0, ((px - x[i]) * dx + (py - y[i]) * dy) / (ds * ds)));
            u = Math.max(u, (distance - s[i]) / ds);
            double error = Math.hypot(px - x[i] - u * dx, py - y[i] - u * dy);
            if (error < best) {
                best = error;
                index = i;
                along = s[i] + u * ds;
            }
        }
        closest = index;
        crossTrack = best;
        distance = Math.min(length, Math.max(distance, along));
        double target = Math.min(length, distance + lookahead);
        int lo = closest, hi = N;
        while (hi - lo > 1) {
            int mid = (lo + hi) / 2;
            if (s[mid] <= target) lo = mid;
            else hi = mid;
        }
        double u = (target - s[lo]) / (s[hi] - s[lo]);
        targetX = x[lo] + u * (x[hi] - x[lo]);
        targetY = y[lo] + u * (y[hi] - y[lo]);
    }
}
