/************************ PROJECT TRIBECBOT *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.subsystems.spindexer;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.KilogramSquareMeters;
import static org.wpilib.units.Units.Seconds;

import com.stuypulse.robot.util.talonfx.config.TalonFXConfig;

import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.MomentOfInertia;
import org.wpilib.units.measure.Time;

import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

public interface SpindexerConstants {
    interface SpindexerSettings {
        double FORWARD_DUTY_CYCLE = 1.0;
        double REVERSE_DUTY_CYCLE = -1.0;

        Current STALL_CURRENT_LIMIT = Amps.of(40.0); // random number as of 3/9

        Current SUPPLY_CURRENT_LIMIT = Amps.of(45);
        Time RAMP_RATE = Seconds.of(0.25);

        Time STALL_DEBOUNCE = Seconds.of(0.5);

        MomentOfInertia J = KilogramSquareMeters.of(0.045);
        double GEAR_RATIO = 11.04 / 1.0;
    }

    interface SpindexerDeviceIds {
        int MOTOR_LEAD = 30;
        int MOTOR_FOLLOW = 31;
    }

    interface SpindexerDeviceConfigs {
        TalonFXConfig SPINDEXER_MOTOR_CONFIG =
                new TalonFXConfig()
                        .withInvertedValue(InvertedValue.Clockwise_Positive)
                        .withNeutralMode(NeutralModeValue.Brake)
                        .withSupplyCurrentLimit(SpindexerSettings.SUPPLY_CURRENT_LIMIT)
                        .withStatorCurrentLimitEnabled(false)
                        .withRampRate(SpindexerSettings.RAMP_RATE)
                        .withSensorToMechanismRatio(SpindexerSettings.GEAR_RATIO);
    }
}
