/************************ PROJECT ZIXI ************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved.*/
/* This work is licensed under the terms of the MIT license.  */
/**************************************************************/
package com.stuypulse.robot.subsystems.superstructure.hood;

import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;
import org.wpilib.math.geometry.Rotation2d;

import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import com.stuypulse.robot.util.talonfx.config.CANCoderConfig;
import com.stuypulse.robot.util.talonfx.config.TalonFXConfig;

public interface HoodConstants {
    interface HoodSettings {
        /**
         * DISCLAIMER: THERE IS NO ABS ENCODER ON THE BOT RN
         * The absolute encoder is mounted on a 11:1 gear reduction relative to the
         * hood mechanism. This means:
         *
         * - The encoder rotates 11 times for every 1 full rotation of the hood.
         * - The hood's physical range of motion is only 30 degrees.
         *
         * Because 30° * 11 = 330°, the encoder will never exceed 360° over the
         * entire hood travel. Therefore, the absolute encoder reading (0–330°)
         * uniquely maps to the hood’s 0–30° mechanical range without any ambiguity.
         *
         */
        double GEAR_RATIO = 125.4;
        double ENCODER_TO_MECH = 11.0;
        double HOOD_HOMING_VOLTAGE = 0.5;

        Rotation2d ENCODER_OFFSET = Rotation2d.fromRotations(0.795);

        Rotation2d MAX_FROM_HORIZON = Rotation2d.fromDegrees(45.0);
        Rotation2d MIN_FROM_HORIZON = Rotation2d.fromDegrees(15.0);
        Rotation2d SOFT_LIMIT = Rotation2d.fromDegrees(.25);
        Rotation2d FORWARD_SOFT_LIMIT = MAX_FROM_HORIZON.minus(SOFT_LIMIT);
        Rotation2d REVERSE_SOFT_LIMIT = MIN_FROM_HORIZON.plus(SOFT_LIMIT);

        double STALL_CURRENT_LIMIT = 0.55;
        double STALL_DEBOUNCE = 0.5;

        public interface Angles {
            LoggedNetworkNumber MANUAL_OVERRIDE = new LoggedNetworkNumber(
                    "InterpolationTesting/Shoot State Target Angle (deg)", 44.0);
            Rotation2d MAX = FORWARD_SOFT_LIMIT;
            Rotation2d MIN = REVERSE_SOFT_LIMIT;
            Rotation2d FERRY_ANGLE = MAX;// Rotation2d.fromDegrees(44.0);

            Rotation2d STOW = Rotation2d.fromDegrees(21.0);
            Rotation2d KB = Rotation2d.fromDegrees(20.0);
            Rotation2d LEFT_CORNER = Rotation2d.fromDegrees(39.0);
            Rotation2d RIGHT_CORNER = Rotation2d.fromDegrees(39.0);
        }
    }

    interface HoodGains {
        double kP = 250.0;
        double kI = 0.0;
        double kD = 2.0;

        double kS = 0.25;
        double kV = 0.0;
        double kA = 0.0;
    }

    interface HoodConfigs {
        TalonFXConfig HOOD_MOTOR_CONFIG = new TalonFXConfig()
                .withInvertedValue(InvertedValue.Clockwise_Positive)
                .withNeutralMode(NeutralModeValue.Brake)
                .withSupplyCurrentLimit(80.0)
                .withStatorCurrentLimitEnabled(false)
                .withRampRate(0.25)
                .withPIDConstants(HoodGains.kP, HoodGains.kI, HoodGains.kD, 0)
                .withFFConstants(HoodGains.kS, HoodGains.kV, HoodGains.kA, 0)
                .withStaticFeedforwardSign(StaticFeedforwardSignValue.UseClosedLoopSign, 0)
                .withSensorToMechanismRatio(HoodSettings.GEAR_RATIO)
                .withSoftLimits(true, true, HoodSettings.FORWARD_SOFT_LIMIT.getRotations(),
                        HoodSettings.REVERSE_SOFT_LIMIT.getRotations());
        CANCoderConfig HOOD_ENCODER_CONFIG = new CANCoderConfig()
                .withSensorDirection(SensorDirectionValue.CounterClockwise_Positive)
                .withAbsoluteSensorDiscontinuityPoint(1.0)
                .withMagnetOffset(HoodSettings.ENCODER_OFFSET.getRotations());
    }
}
