/************************ PROJECT TRIBECBOT *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.subsystems.intake;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Volts;

import com.stuypulse.robot.util.talonfx.logged.TalonFXInputs;

import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Voltage;

import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.AutoLogOutput;

public interface IntakeIO {
    @AutoLog
    class IntakeIOInputs {
        TalonFXInputs pivotInputs = new TalonFXInputs();
        TalonFXInputs leftMotorInputs = new TalonFXInputs();
        TalonFXInputs rightMotorInputs = new TalonFXInputs();
    }

    enum PivotIOOutputMode {
        POSITION,
        VOLTAGE,
        TORQUE_CURRENT,
        STOP
    }

    enum RollerIOOutputMode {
        DUTY_CYCLE,
        STOP
    }

    class IntakeIOOutputs {
        @AutoLogOutput(key = "Intake/Pivot Mode")
        PivotIOOutputMode pivotMode = PivotIOOutputMode.POSITION;

        @AutoLogOutput(key = "Intake/Roller Mode")
        RollerIOOutputMode rollerMode = RollerIOOutputMode.DUTY_CYCLE;

        @AutoLogOutput(key = "Intake/Pivot Target Position")
        Angle pivotTargetPosition = Degrees.zero();

        @AutoLogOutput(key = "Intake/Pivot Target Voltage")
        Voltage pivotTargetVoltage = Volts.zero();

        @AutoLogOutput(key = "Intake/Pivot Target Current")
        Current pivotTargetCurrent = Amps.zero();

        @AutoLogOutput(key = "Intake/Roller Target Duty Cycle")
        double rollerTargetDutyCycle = 0.0;
    }

    default void updateInputs(IntakeIOInputs inputs) {}

    default void applyOutputs(IntakeIOOutputs outputs) {}

    default void seedPivot(Angle position) {}
}
