package org.firstinspires.ftc.teamcode.opmode;

import org.firstinspires.ftc.teamcode.config.RobotConfig.Lift;
import org.junit.Test;

import static org.junit.Assert.*;

public final class TeleOpProfileTest {
    @Test
    public void currentBuildEnablesBothProfilesWithTheTestedTargets() {
        for (TeleOpProfile profile : TeleOpProfile.values()) {
            assertTrue(profile.liftEnabled(Lift.COMPETITION_ENABLED,
                    Lift.DISCONNECTED_BENCH_TEST, Lift.ASSEMBLED_TRAVEL_VERIFIED));
        }
        assertEquals(1.0, Lift.TEST_UP, 0);
        assertEquals(0.0, Lift.TEST_DOWN, 0);
    }

    @Test
    public void competitionRequiresVerifiedAssembledTravelAndExplicitEnablement() {
        assertFalse(TeleOpProfile.COMPETITION.liftEnabled(true, false, false));
        assertFalse(TeleOpProfile.COMPETITION.liftEnabled(true, true, true));
        assertFalse(TeleOpProfile.COMPETITION.liftEnabled(false, false, true));
        assertTrue(TeleOpProfile.COMPETITION.liftEnabled(true, false, true));
        assertTrue(TeleOpProfile.TEST.liftEnabled(true, false, true));
        assertTrue(TeleOpProfile.TEST.liftEnabled(false, true, false));
        assertFalse(TeleOpProfile.TEST.liftEnabled(false, false, false));
    }

    @Test
    public void testProfileNeverCommandsShooterOrFeederPowerEvenWithRtRequest() {
        for (double configuredPower : new double[] {0.0, 0.5, 0.95, 1.0}) {
            assertEquals(0.0, TeleOpProfile.TEST.shooterPower(configuredPower), 0.0);
        }
        assertEquals(0.0, TeleOpProfile.TEST.feederPower(false), 0.0);
        assertEquals(0.0, TeleOpProfile.TEST.feederPower(true), 0.0);
    }

    @Test
    public void competitionProfilePreservesShooterAndRtFeederCommands() {
        assertEquals(0.95, TeleOpProfile.COMPETITION.shooterPower(0.95), 0.0);
        assertEquals(0.0, TeleOpProfile.COMPETITION.feederPower(false), 0.0);
        assertEquals(1.0, TeleOpProfile.COMPETITION.feederPower(true), 0.0);
    }
}
