package com.stuypulse.robot.subsystems.intake;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Volts;

import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Voltage;

public interface IntakeConstants {
    interface IntakeSettings {
        Angle PIVOT_STOW_ANGLE = Degrees.of(71.0);
        Angle PIVOT_DEPLOY_ANGLE = Degrees.of(-10.0);
        Angle PIVOT_DIGEST_ANGLE = Degrees.of(30);

        Angle ANGLE_THRESHOLD_FOR_HOLDING_VOLTAGE = Degrees.of(20.0);
        Angle ROLLER_START_THRESHOLD = Degrees.of(10);
        // Idk bru ts was in the Tribecbot code
        Current PIVOT_STALL_CURRENT = Amps.zero();

        Current PUSHDOWN_CURRENT = Amps.of(-55);
        Voltage HOMING_VOLTAGE = Volts.of(-3);

        double FORWARD_DUTY_CYCLE = 1;
        double REVERSE_DUTY_CYCLE = -1;
    }
}
