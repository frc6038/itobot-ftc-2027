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
}
