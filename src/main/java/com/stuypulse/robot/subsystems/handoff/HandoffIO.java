/************************ PROJECT TRIBECBOT *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.subsystems.handoff;

import com.stuypulse.robot.util.talonfx.logged.TalonFXInputs;

import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.AutoLogOutput;

public interface HandoffIO {
    @AutoLog
    class HandoffIOInputs {
        TalonFXInputs handoffMotorLeaderInputs = new TalonFXInputs();
        TalonFXInputs handoffMotorFollowerInputs = new TalonFXInputs();
    }

    enum HandoffIOOutputMode {
        DUTY_CYCLE,
        STOP
    }

    class HandoffIOOutputs {
        @AutoLogOutput(key = "Handoff/Output Mode")
        HandoffIOOutputMode handoffMode = HandoffIOOutputMode.DUTY_CYCLE;

        @AutoLogOutput(key = "Handoff/Target Duty Cycle")
        double handoffDutyCycle = 0.0;
    }

    default void updateInputs(HandoffIOInputs inputs) {}

    default void applyOutputs(HandoffIOOutputs outputs) {}
}
