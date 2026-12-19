package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.drive.RevMecanumDriveIO;

import java.util.List;

/** Scoped to drive-only diagnostics. One bulk packet per hub per encoder snapshot. */
final class DriveSnapshot {
    private final List<LynxModule> hubs;
    private final LynxModule.BulkCachingMode[] previous;
    private final int[] counts;
    private int changed;

    DriveSnapshot(HardwareMap map, int count) {
        if (count != 3 && count != 4) throw new IllegalArgumentException("Encoder layout");
        counts = new int[count];
        hubs = map.getAll(LynxModule.class);
        previous = new LynxModule.BulkCachingMode[hubs.size()];
        try {
            for (LynxModule hub : hubs) {
                previous[changed] = hub.getBulkCachingMode();
                changed++;
                hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
            }
        } catch (RuntimeException e) {
            close();
            throw e;
        }
    }

    int[] read(RevMecanumDriveIO io) {
        for (int i = 0; i < hubs.size(); i++) hubs.get(i).clearBulkCache();
        io.readPositions(counts);
        return counts;
    }

    void close() {
        RuntimeException failure = null;
        while (changed > 0) {
            int i = --changed;
            try {
                hubs.get(i).setBulkCachingMode(previous[i]);
            } catch (RuntimeException e) {
                if (failure == null) failure = e;
            }
        }
        if (failure != null) throw failure;
    }
}
