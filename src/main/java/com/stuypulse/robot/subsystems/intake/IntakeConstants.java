/************************ PROJECT TRIBECBOT *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.subsystems.intake;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Grams;
import static org.wpilib.units.Units.KilogramSquareMeters;
import static org.wpilib.units.Units.Kilograms;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Volts;

import com.stuypulse.robot.util.talonfx.config.TalonFXConfig;

import org.wpilib.simulation.SingleJointedArmSim;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Mass;
import org.wpilib.units.measure.MomentOfInertia;
import org.wpilib.units.measure.Time;
import org.wpilib.units.measure.Voltage;

import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;

public interface IntakeConstants {
    interface IntakeSettings {
        double PIVOT_GEAR_RATIO = 32.0 / 20.0 * 64.0 / 18.0 * 60.0 / 8.0;
        Distance PIVOT_LENGTH = Meters.of(0.4);
        Mass PIVOT_MASS = Kilograms.of(2.0);
        MomentOfInertia PIVOT_MOI =
                KilogramSquareMeters.of(
                        SingleJointedArmSim.estimateMOI(
                                PIVOT_LENGTH.in(Meters), PIVOT_MASS.in(Grams)));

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

        Time PIVOT_STALL_DEBOUNCE = Seconds.of(1.0);
        Time PIVOT_POSITION_DEBOUNCE_RISE = Seconds.of(0.5);
        Time PIVOT_POSITION_DEBOUNCE_FALL = Seconds.of(0.1);
    }

    interface IntakePorts {
        int PIVOT = 20;
        int ROLLER_LEADER = 21;
        int ROLLER_FOLLOWER = 31;
    }

    interface IntakeDeviceConfigs {
        TalonFXConfig PIVOT =
                new TalonFXConfig()
                        .withInvertedValue(InvertedValue.Clockwise_Positive)
                        .withNeutralMode(NeutralModeValue.Brake)
                        .withSupplyCurrentLimit(20.0) // was 60 on practice day
                        .withStatorCurrentLimitEnabled(false)
                        .withRampRate(0.25)
                        .withPIDConstants(IntakeGains.kP, IntakeGains.kI, IntakeGains.kD, 0)
                        .withFFConstants(
                                IntakeGains.kS, IntakeGains.kV, IntakeGains.kA, IntakeGains.kG, 0)
                        .withStaticFeedforwardSign(StaticFeedforwardSignValue.UseVelocitySign, 0)
                        .withGravityType(GravityTypeValue.Arm_Cosine)
                        .withSensorToMechanismRatio(IntakeSettings.PIVOT_GEAR_RATIO);

        TalonFXConfig ROLLERS =
                new TalonFXConfig()
                        .withInvertedValue(InvertedValue.Clockwise_Positive)
                        .withNeutralMode(NeutralModeValue.Coast)
                        .withSupplyCurrentLimit(37.0)
                        .withStatorCurrentLimitEnabled(false)
                        .withRampRate(0.50);
    }

    interface IntakeGains {
        double kP = 125.0;
        double kI = 0.0;
        double kD = 10.0;

        double kS = 0.0;
        double kV = 0.12;
        double kA = 0.0;

        double kG = 0.5;
    }
}
