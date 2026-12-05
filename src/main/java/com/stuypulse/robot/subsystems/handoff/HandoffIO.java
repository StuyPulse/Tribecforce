/************************ PROJECT ZIXI ************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved.*/
/* This work is licensed under the terms of the MIT license.  */
/**************************************************************/
package com.stuypulse.robot.subsystems.handoff;

import com.stuypulse.robot.util.talonfx.logged.TalonFXInputs;

import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.AutoLogOutput;

public interface HandoffIO {
    @AutoLog
    public static class HandoffIOInputs {
        public TalonFXInputs handoffMotorLeaderInputs = new TalonFXInputs();
        public TalonFXInputs handoffMotorFollowerInputs = new TalonFXInputs();
    }

    public enum HandoffIOOutputMode {
        DUTY_CYCLE,
        STOP
    }

    public static class HandoffIOOutputs {
        @AutoLogOutput(key = "Handoff/Output Mode")
        public HandoffIOOutputMode handoffMode = HandoffIOOutputMode.DUTY_CYCLE;

        @AutoLogOutput(key = "Handoff/Target Duty Cycle")
        public double handoffDutyCycle = 0.0;
    }

    public default void updateInputs(HandoffIOInputs inputs) {}

    public default void applyOutputs(HandoffIOOutputs outputs) {}
}
