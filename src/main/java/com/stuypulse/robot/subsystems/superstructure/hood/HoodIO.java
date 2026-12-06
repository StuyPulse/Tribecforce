/************************ PROJECT ZIXI ************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved.*/
/* This work is licensed under the terms of the MIT license.  */
/**************************************************************/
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
    public static class HoodIOInputs {
        TalonFXInputs motorInputs = new TalonFXInputs();
        double hoodMotorClosedLoopError = 0.0;
    }

    public static enum HoodIOOutputMode {
        POSITION,
        VOLTAGE,
        STOP
    }

    public static class HoodIOOutputs {
        @AutoLogOutput(key = "Superstruture/Hood/Output Mode")
        public HoodIOOutputMode outputMode = HoodIOOutputMode.POSITION;

        @AutoLogOutput(key = "Superstructure/Hood/Target Position")
        public Angle position = Degrees.zero();

        @AutoLogOutput(key = "Superstructure/Hood/Target Voltage")
        public Voltage voltage = Volts.zero();
    }

    public default void readInputs(HoodIOInputs inputs) {}

    public default void applyOutputs(HoodIOOutputs ouptuts) {}

    public default void seedHoodPosition(Angle position) {}
}
