package org.firstinspires.ftc.teamcode.opmode;

import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.mechanisms.intake.IntakeIO;
import org.firstinspires.ftc.teamcode.mechanisms.intake.IntakeSubsystem;
import org.junit.Test;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

public final class MainTeleOpIntakeControlsTest {
    private static final double EPSILON = 1e-9;

    private static final class FakeIntakeIO implements IntakeIO {
        double power;

        @Override
        public void setPower(double power) {
            this.power = power;
        }
    }

    private final FakeIntakeIO io = new FakeIntakeIO();
    private final IntakeSubsystem intake = new IntakeSubsystem(io,
            RobotConfig.Intake.INTAKE_POWER, RobotConfig.Intake.OUTTAKE_POWER,
            RobotConfig.Intake.TRIGGER_DEADBAND);

    @Test
    public void everyButtonCombinationHasExpectedIntakeAndFeederOutput() {
        assertControls(false, false, 0.0, 0.0, false);
        assertControls(true, false, 0.0, 1.0, false);
        assertControls(false, true, 0.0, 1.0, true);
        assertControls(true, true, 0.0, 0.0, false);
        assertControls(false, false, 1.0, -0.75, false);
        assertControls(true, false, 1.0, 0.0, false);
        assertControls(false, true, 1.0, 0.0, false);
        assertControls(true, true, 1.0, 0.0, false);
    }

    @Test
    public void releasingControlsStopsBothMechanisms() {
        assertControls(false, true, 0.0, 1.0, true);
        assertControls(false, false, 0.0, 0.0, false);
        assertControls(false, false, 1.0, -0.75, false);
        assertControls(false, false, 0.0, 0.0, false);
    }

    @Test
    public void triggerDeadbandDoesNotConflictWithForwardOrFeeder() {
        double deadband = RobotConfig.Intake.TRIGGER_DEADBAND;
        assertControls(false, false, deadband, 0.0, false);
        assertControls(false, true, deadband, 1.0, true);
        assertControls(true, false, deadband + 0.01, 0.0, false);
        assertControls(false, false, deadband + 0.01, -0.75, false);
    }

    @Test
    public void invalidTriggerStopsBothMechanisms() {
        assertControls(false, true, 0.0, 1.0, true);
        assertControls(false, true, Double.NaN, 0.0, false);
        assertControls(false, false, Double.POSITIVE_INFINITY, 0.0, false);
    }

    @Test
    public void disabledIntakeCannotRunFeeder() {
        assertFalse(MainTeleOp.updateIntakeControls(null, false, true, 0.0));
    }

    private void assertControls(boolean x, boolean y, double leftTrigger,
            double expectedIntakePower, boolean expectedFeeder) {
        boolean feeder = MainTeleOp.updateIntakeControls(intake, x, y, leftTrigger);
        assertEquals(expectedIntakePower, io.power, EPSILON);
        assertEquals(expectedIntakePower, intake.getCommandedPower(), EPSILON);
        if (expectedFeeder) {
            assertTrue(feeder);
        } else {
            assertFalse(feeder);
        }
    }
}
