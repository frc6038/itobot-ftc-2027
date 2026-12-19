package org.firstinspires.ftc.teamcode.vision;

import static org.firstinspires.ftc.teamcode.vision.VisionPortalVisionIO.select;
import static org.junit.Assert.*;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.apriltag.*;
import org.junit.Test;

import java.util.Arrays;

public class ScorableTargetTest {
    private static final long NOW = 500000000L;
    private final AprilTagLibrary library = AprilTagGameDatabase.getBioBuzzTagLibrary();

    private AprilTagDetection cluster(int id, double roll, double range, double bearing, long ns) {
        return new AprilTagClusterDetection(
                50,
                library.lookupCluster(id),
                DistanceUnit.INCH,
                new AprilTagPoseFtc(0, 20, 0, 0, 0, roll, range, bearing, 0),
                null,
                null,
                ns);
    }

    @Test
    public void sdk12NamesUnitsAndUprightCell() {
        AprilTagDetection redDown = cluster(30, 159, 20, 0, NOW);
        AprilTagDetection redUp = cluster(34, -19, 40, -10, NOW);
        AprilTagDetection blueUp = cluster(38, 0, 20, 0, NOW);
        TargetObservation red = select(Arrays.asList(redDown, blueUp, redUp), "RED", NOW);
        assertEquals("RED AUDIENCE", red.identity);
        assertEquals(50, red.coveragePercent, 0);
        assertEquals(1.016, red.rangeMeters, 1e-9);
        assertEquals(Math.toRadians(-10), red.bearingRadians, 1e-9);
        assertEquals("BLUE AUDIENCE", select(Arrays.asList(redUp, blueUp), "BLUE", NOW).identity);
        assertEquals(
                "BLUE SCORING",
                select(Arrays.asList(cluster(42, 0, 20, 0, NOW)), "BLUE", NOW).identity);
        assertFalse(select(Arrays.asList(redUp), "NOT SELECTED", NOW).visible);
        assertFalse(select(Arrays.asList(redUp, cluster(30, 5, 20, 0, NOW)), "RED", NOW).visible);
    }

    @Test
    public void rejectInvalidStaleFutureAndWrongAlliance() {
        assertFalse(
                select(
                                Arrays.asList(
                                        null,
                                        cluster(38, 0, 1, 0, NOW),
                                        cluster(30, 90, 1, 0, NOW),
                                        cluster(34, -90, 1, 0, NOW),
                                        cluster(34, 0, 0, 0, NOW),
                                        cluster(34, 0, Double.NaN, 0, NOW),
                                        cluster(34, Double.NaN, 1, 0, NOW),
                                        cluster(34, 0, 1, Double.NaN, NOW),
                                        cluster(34, 0, 1, 0, NOW + 1),
                                        cluster(34, 0, 1, 0, NOW - 100000001L)),
                                "RED",
                                NOW)
                        .visible);
    }

    @Test
    public void preserveSdkPoseAndTranslateRawCartesianCoordinatesExactlyOnce() {
        AprilTagDetection detection = new AprilTagClusterDetection(80, library.lookupCluster(30),
                DistanceUnit.INCH, new AprilTagPoseFtc(12, 16, -4, 7, 0, 0, 20, -36.87, -14.04),
                null, null, NOW);
        TargetObservation raw = select(Arrays.asList(detection), "RED", NOW);
        assertEquals(.508, raw.rangeMeters, 1e-9);
        assertEquals(Math.toRadians(-36.87), raw.bearingRadians, 1e-9);
        assertEquals(Math.toRadians(-14.04), raw.elevationRadians, 1e-9);
        TargetObservation old = VisionMount.previousCamera(raw);
        assertEquals(.3048, old.xMeters, 1e-9);
        assertEquals(.5264, old.yMeters, 1e-9);
        assertEquals(.0184, old.zMeters, 1e-9);
        assertEquals(Math.hypot(.3048, .5264), old.rangeMeters, 1e-9);
        assertEquals(Math.atan2(-.3048, .5264), old.bearingRadians, 1e-9);
        assertEquals(Math.atan2(.0184, old.rangeMeters), old.elevationRadians, 1e-9);
        assertEquals(raw.yawRadians, old.yawRadians, 0);
        assertEquals(raw.identity, old.identity);
        assertEquals(raw.timestampNanos, old.timestampNanos);
        assertEquals(.4064, raw.yMeters, 1e-9);
        assertFalse(VisionMount.previousCamera(old).visible);
    }

    @Test
    public void heightDoesNotChangeHorizontalDistanceOrBearing() {
        for (double height : new double[]{-.5, 0, .7}) {
            TargetObservation raw = TargetObservation.camera("RED SCORING", 1, 0, .2, NOW,
                    50, 0, 1, height, Math.atan2(height, 1));
            TargetObservation old = VisionMount.previousCamera(raw);
            assertEquals(1.12, old.rangeMeters, 1e-9);
            assertEquals(0, old.bearingRadians, 1e-9);
            assertEquals(Math.atan2(height + .12, 1.12), old.elevationRadians, 1e-9);
        }
        assertFalse(VisionMount.previousCamera(TargetObservation.camera("RED SCORING",
                1, 0, .2, NOW, 50, 0, 1, Double.NaN, 0)).visible);
    }
}
