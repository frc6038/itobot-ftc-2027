package org.firstinspires.ftc.teamcode.opmode;

import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.mechanisms.intake.IntakeIO;
import org.firstinspires.ftc.teamcode.mechanisms.intake.IntakeSubsystem;
import org.junit.Test;

import static org.junit.Assert.*;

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

    private final IntakeSubsystem intake = new IntakeSubsystem(
            io,
            RobotConfig.Intake.INTAKE_POWER,
            RobotConfig.Intake.OUTTAKE_POWER,
            RobotConfig.Intake.TRIGGER_DEADBAND
    );

    @Test
    public void everyInputCombinationHasExpectedOutput() {
        assertControls(0.0, 0.0, false, 0.0, false);
        assertControls(1.0, 0.0, false, 1.0, false);
        assertControls(0.0, 1.0, false, 1.0, true);
        assertControls(0.0, 0.0, true, -0.75, false);

        assertControls(1.0, 1.0, false, 0.0, false);
        assertControls(1.0, 0.0, true, 0.0, false);
        assertControls(0.0, 1.0, true, 0.0, false);
        assertControls(1.0, 1.0, true, 0.0, false);
    }

    @Test
    public void releasingControlsStopsBothMechanisms() {
        assertControls(0.0, 1.0, false, 1.0, true);
        assertControls(0.0, 0.0, false, 0.0, false);

        assertControls(0.0, 0.0, true, -0.75, false);
        assertControls(0.0, 0.0, false, 0.0, false);
    }

    @Test
    public void leftTriggerDeadbandIsRespected() {
        double deadband = RobotConfig.Intake.TRIGGER_DEADBAND;

        assertControls(deadband, 0.0, false, 0.0, false);
        assertControls(deadband + 0.01, 0.0, false, 1.0, false);
        assertControls(deadband, 1.0, false, 1.0, true);
    }

    @Test
    public void rightTriggerDeadbandIsRespected() {
        double deadband = RobotConfig.Intake.TRIGGER_DEADBAND;

        assertControls(0.0, deadband, false, 0.0, false);
        assertControls(0.0, deadband + 0.01, false, 1.0, true);
        assertControls(1.0, deadband, false, 1.0, false);
    }

    @Test
    public void invalidInputsStopBothMechanisms() {
        assertControls(0.0, 1.0, false, 1.0, true);

        assertControls(Double.NaN, 1.0, false, 0.0, false);
        assertControls(1.0, Double.NaN, false, 0.0, false);
        assertControls(Double.POSITIVE_INFINITY, 0.0, false, 0.0, false);
        assertControls(0.0, Double.NEGATIVE_INFINITY, true, 0.0, false);
    }

    @Test
    public void disabledIntakeCannotRunFeeder() {
        assertFalse(MainTeleOp.updateIntakeControls(
                null, 0.0, 1.0, false
        ));
    }

    private void assertControls(
            double leftTrigger,
            double rightTrigger,
            boolean reverse,
            double expectedPower,
            boolean expectedFeeder
    ) {
        boolean feeder = MainTeleOp.updateIntakeControls(
                intake,
                leftTrigger,
                rightTrigger,
                reverse
        );

        assertEquals(expectedPower, io.power, EPSILON);
        assertEquals(expectedPower, intake.getCommandedPower(), EPSILON);
        assertEquals(expectedFeeder, feeder);
    }
}
