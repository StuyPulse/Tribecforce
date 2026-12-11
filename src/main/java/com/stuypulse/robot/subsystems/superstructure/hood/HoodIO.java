/************************ PROJECT TRIBECBOT *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.subsystems.superstructure.hood;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Volts;

import com.stuypulse.robot.util.talonfx.logged.TalonFXInputs;

import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Voltage;

import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.AutoLogOutput;

public interface HoodIO {
    @AutoLog
    class HoodIOInputs {
        TalonFXInputs motorInputs = new TalonFXInputs();
        double hoodMotorClosedLoopError = 0.0;
    }

    enum HoodIOOutputMode {
        POSITION,
        VOLTAGE,
        STOP
    }

    class HoodIOOutputs {
        @AutoLogOutput(key = "Superstructure/Hood/Output Mode")
        HoodIOOutputMode outputMode = HoodIOOutputMode.POSITION;

        @AutoLogOutput(key = "Superstructure/Hood/Target Position")
        Angle targetPosition = Degrees.zero();

        @AutoLogOutput(key = "Superstructure/Hood/Target Voltage")
        Voltage voltage = Volts.zero();
    }

    default void updateInputs(HoodIOInputs inputs) {}

    default void applyOutputs(HoodIOOutputs ouptuts) {}

    default void seedHoodPosition(Angle position) {}
}
