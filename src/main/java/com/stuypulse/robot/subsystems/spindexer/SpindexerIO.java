/************************ PROJECT ZIXI ************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved.*/
/* This work is licensed under the terms of the MIT license.  */
/**************************************************************/
package com.stuypulse.robot.subsystems.spindexer;

import com.stuypulse.robot.util.talonfx.logged.TalonFXInputs;

import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.AutoLogOutput;

public interface SpindexerIO {
    @AutoLog
    class SpindexerIOInputs {
        TalonFXInputs spindexerLeaderMotor = new TalonFXInputs();
        TalonFXInputs spindexerFollowerMotor = new TalonFXInputs();
    }

    class SpindexerIOOutputs {
        @AutoLogOutput(key = "Spindexer/OutputMode")
        SpindexerOutputMode outputMode = SpindexerOutputMode.STOP;
        
        @AutoLogOutput(key = "Spindexer/Duty Cycle")
        double dutyCycle = 0.0;
    }

    enum SpindexerOutputMode {
        STOP,
        DUTY_CYCLE
    }

    public default void updateInputs(SpindexerIOInputs inputs) {}

    public default void applyOutputs(SpindexerIOOutputs outputs) {}
}
