package org.firstinspires.ftc.teamcode.vision;

import static org.junit.Assert.*;
import java.util.Arrays;
import java.util.List;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.apriltag.*;
import org.junit.Test;

public class InitialHiveTest {
    private final AprilTagLibrary sdk = AprilTagGameDatabase.getBioBuzzTagLibrary();
    private static final long NOW = 1_000_000_000L;

    private AprilTagDetection cell(int id, double roll) {
        return new AprilTagClusterDetection(75, sdk.lookupCluster(id), DistanceUnit.INCH,
                new AprilTagPoseFtc(0, 40, 0, 0, 0, roll, 40, 0, 0), null, null, NOW);
    }

    @Test public void mirrorClustersMustActuallyBeUpright() {
        for (int i = 0; i < 4; i++) {
            List<AprilTagDetection> flipped = Arrays.asList(cell(30+i, 7), cell(34+i, 176),
                    cell(38+i, -6), cell(42+i, -175));
            assertEquals("RED SCORING", VisionPortalVisionIO.select(flipped, "RED", NOW).identity);
            assertEquals("BLUE AUDIENCE", VisionPortalVisionIO.select(flipped, "BLUE", NOW).identity);
            List<AprilTagDetection> inactive = Arrays.asList(cell(30+i, -90), cell(38+i, 90));
            assertFalse(VisionPortalVisionIO.select(inactive, "RED", NOW).visible);
            assertFalse(VisionPortalVisionIO.select(inactive, "BLUE", NOW).visible);
        }
    }

    @Test public void stagedClustersAndRollBoundary() {
        for (int i = 0; i < 4; i++) {
            List<AprilTagDetection> staged = Arrays.asList(cell(30+i, 170), cell(34+i, 5),
                    cell(38+i, -179), cell(42+i, -8));
            assertEquals("RED AUDIENCE", VisionPortalVisionIO.select(staged, "RED", NOW).identity);
            assertEquals("BLUE SCORING", VisionPortalVisionIO.select(staged, "BLUE", NOW).identity);
        }
        for (double roll : new double[]{90, -90, 180, Double.NaN}) {
            List<AprilTagDetection> invalid = Arrays.asList(cell(34, roll), cell(42, roll));
            assertFalse(VisionPortalVisionIO.select(invalid, "RED", NOW).visible);
            assertFalse(VisionPortalVisionIO.select(invalid, "BLUE", NOW).visible);
        }
    }
}
