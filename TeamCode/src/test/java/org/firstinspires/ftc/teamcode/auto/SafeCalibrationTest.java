package org.firstinspires.ftc.teamcode.auto;

import static org.junit.Assert.*;

import java.io.File;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;

public class SafeCalibrationTest {
    @Rule public TemporaryFolder folder = new TemporaryFolder();

    private static final String HEADER = "session=test source=f88591a debug CompetitionPathDryRun\n";
    private static final String START = "start target=RED SCORING settings=[] driveEncoders=FL,FR,RL "
            + "segment=MEASURE full=false mm=0 measuredTicks=0.0 approved=true\n";
    // Synthetic encoder deltas deliberately differ from the nominal target.
    private static final String END = "ns=123 event=END state=COMPLETE leg=1 primitive=MEASURE/P0 "
            + "phase=Settled ticks=[396, 398, 399] turn=0.00 reason=Settled MEASURE ticks=397.75 "
            + "STOP, measure mm, re-INIT enc=[123, 123, 123] applied=0.0,0.0 dropped=0\n";

    private void write(String name, String text) throws Exception {
        Files.write(new File(folder.getRoot(), name).toPath(), text.getBytes(StandardCharsets.UTF_8));
    }

    private SafeCalibration load() {
        SafeCalibration c = new SafeCalibration(folder.getRoot());
        c.load();
        return c;
    }

    @Test public void latestStartedTrialSurvivesRestartAndLogRemoval() throws Exception {
        write("100.log", HEADER + START + END);
        write("200.log", HEADER + START.replace("MEASURE", "P1"));
        write("300.log", HEADER + "event=END state=ABORT reason=FTC STOP");
        write("400.log", "session=test source=f88591a debug SafeAuto\n");
        SafeCalibration c = load();
        assertTrue(c.reason, c.pendingImport);
        assertEquals(397.75, c.ticks, 0);
        assertEquals(.265 / 397.75, c.scale, 1e-15);
        assertTrue(c.save(SafeCalibration.REPORTED_MM));
        Files.delete(new File(folder.getRoot(), "100.log").toPath());
        SafeCalibration fresh = load();
        assertFalse(fresh.pendingImport);
        assertEquals("100.log", fresh.source);
        assertEquals(c.scale, fresh.scale, 0);
        assertEquals("", fresh.reason);
        assertFalse(new SafeMission(SafeMission.Mode.DRIVE, new SafeMission.Approval(),
                0, false, fresh.scale, 1).done());
        assertFalse(new SafeMission.Approval().veto(SafeMission.Mode.AUTO, 1, true).isEmpty());
    }

    @Test public void neverSubstituteAnEarlierSuccess() throws Exception {
        write("100.log", HEADER + START + END);
        write("200.log", HEADER + START + "ns=1 event=END state=ABORT reason=Operator abort enc=[]");
        assertTrue(load().reason.contains("Operator abort"));
        for (String bad : new String[]{"", END.replace("397.75", "400.0"),
                END.replace("phase=Settled", "phase=Drive"), END.replace("0.0,0.0", "0.1,0.0"),
                END.replace("396, 398, 399", "351, 400, 440"),
                END.replace("396, 398, 399", "450, 450, 450").replace("397.75", "450")}) {
            write("200.log", HEADER + START + bad);
            SafeCalibration c = load();
            assertFalse(c.reason.isEmpty());
            assertTrue(Double.isNaN(c.scale));
            assertFalse(c.save(265));
        }
    }

    @Test public void incompleteNewMeasurementInvalidatesOldProfile() throws Exception {
        write("100.log", HEADER + START + END);
        SafeCalibration c = load();
        assertTrue(c.save(265));
        assertTrue(c.begin("new"));
        assertTrue(load().reason.contains("interrupted"));
        MotionPrimitive.Straight m = new MotionPrimitive.Straight();
        m.position = 400;
        assertFalse(c.settled(m));
        assertTrue(Double.isNaN(load().scale));
    }

    @Test public void newTrialRequiresConfirmationAfterStop() {
        SafeCalibration c = load();
        assertTrue(c.pendingImport);
        assertEquals(0.0006834300451321728, c.scale, 0);
        assertTrue(c.save(265));
        assertEquals(c.scale, load().scale, 0);
        assertTrue(c.begin("new"));
        MotionPrimitive.Straight m = new MotionPrimitive.Straight();
        long ns = 1_000_000_000L;
        int pos = 0;
        for (int i = 0; i < 180 && !m.done; i++) {
            m.step(ns, new int[]{pos, pos, pos}, 0, m.ready ? 1 : 0);
            if (m.sign != 0 && !m.braking) pos += 5;
            ns += 20_000_000L;
        }
        assertTrue(m.state, c.settled(m));
        SafeCalibration pending = load();
        assertTrue(pending.awaitingDistance);
        assertTrue(Double.isNaN(pending.scale));
        assertFalse(pending.save(99));
        assertTrue(pending.save(271));
        assertEquals(.271 / m.position, load().scale, 1e-15);
    }

    @Test public void corruptedProfileLocksDrive() throws Exception {
        write("safe-drive-v1.txt", "SAFE1 trial 265 400 0.01\n");
        assertTrue(Double.isNaN(load().scale));
        write("safe-drive-v1.txt", "SAFE1 trial 265 NaN NaN\n");
        assertFalse(load().reason.isEmpty());
        write("safe-drive-v1.txt", "");
        assertTrue(load().reason.contains("Incomplete"));
    }
}
