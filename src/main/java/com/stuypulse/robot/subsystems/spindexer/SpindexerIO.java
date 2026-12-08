/************************ PROJECT TRIBECBOT *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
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

    default void updateInputs(SpindexerIOInputs inputs) {}

    default void applyOutputs(SpindexerIOOutputs outputs) {}
}
