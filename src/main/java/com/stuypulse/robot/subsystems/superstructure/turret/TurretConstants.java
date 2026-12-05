/************************ PROJECT ZIXI ************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved.*/
/* This work is licensed under the terms of the MIT license.  */
/**************************************************************/
package com.stuypulse.robot.subsystems.superstructure.turret;

import static org.wpilib.units.Units.*;

import com.stuypulse.robot.util.talonfx.config.CANCoderConfig;
import com.stuypulse.robot.util.talonfx.config.TalonFXConfig;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.util.Units;
import org.wpilib.units.measure.*;

import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;

import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

public interface TurretConstants {
    interface TurretSettings {
        AngularVelocity MAX_VEL = DegreesPerSecond.of(600.0); /* unused */
        AngularAcceleration MAX_ACCEL = DegreesPerSecondPerSecond.of(600.0); /* unused */
        Angle TOLERANCE = Degrees.of(2.0);
        LoggedNetworkNumber SOTM_TOLERANCE_THRESHOLD_METERS =
                new LoggedNetworkNumber(
                        "Superstructure/Turret/SOTM Tolerance Dist Threshold (Meters)", 1.75);
        LoggedNetworkNumber SOTM_TOLERANCE_CLOSE =
                new LoggedNetworkNumber("Superstructure/Turret/SOTM Tolerance (Close)", 10.0);
        LoggedNetworkNumber SOTM_TOLERANCE_FAR =
                new LoggedNetworkNumber(
                        "Superstructure/Turret/SOTM Tolerance (Far)",
                        6.0); /* Rotation2d.fromDegrees(10.0); */
        Angle FOTM_TOLERANCE = Degrees.of(10.0);
        Angle KB = Degrees.of(0.0);
        Angle LEFT_CORNER = Degrees.of(-233.0);
        Angle RIGHT_CORNER = Degrees.of(53.0);
        double RESOLUTION_OF_ABSOLUTE_ENCODER = 0.1;
        Time WRAP_DEBOUNCE = Seconds.of(0.5);
        Angle SETPOINT_FILTER_THRESHOLD_DEG = Degrees.of(0.5);
        Angle MAX_THEORETICAL_ROTATION = Degrees.of(612);
        Angle MIN_THEORETICAL_ROTATION = Degrees.of(-612);
        /* CONSTANTS */
        Angle RANGE_CW = Degrees.of(90.0); /* -360.0 */
        Angle RANGE_CCW = Degrees.of(-360.0); /* 85.0; */ /* -397.0 is further */
        Angle GAIN_SWITCHING_THRESHOLD_START = Degrees.of(30);
        Angle GAIN_SWITCHING_THRESHOLD_END = Degrees.of(3);
        Transform2d TURRET_OFFSET =
                new Transform2d(
                        Units.inchesToMeters(-4.0), Units.inchesToMeters(8.0), Rotation2d.ZERO);
        Distance TURRET_HEIGHT = Inches.of(0.0);
        double GEAR_RATIO_MOTOR_TO_MECH = (60.0 / 9.0) * (95.0 / 12.0); /* 1425.0 / 36.0; */
        Time READY_TO_SHOOT_DEBOUNCE = Milliseconds.of(50);

        /*
         * LoggedNetworkNumber ARBITRARY_kA_TERM = new //
         * LoggedNetworkNumber("Superstructure/Turret/Gains/arbitrary kA", 1.5);
         */
        interface BigGear {
            int TEETH = 95;
        }

        interface Encoder17t {
            int TEETH = 17;
            Angle OFFSET = Rotations.of(-0.185);
        }

        interface Encoder18t {
            int TEETH = 18;
            Angle OFFSET = Rotations.of(-0.814);
        }

        interface SoftwareLimit {
            Angle FORWARD_MAX_ROTATIONS = Degrees.of(210.0 / 360.0);
            Angle BACKWARDS_MAX_ROTATIONS = Degrees.of(-210.0 / 360.0);
        }
    }

    public interface TurretGains {
        public interface slot0 {
            double kP = 200.0;
            double kI = 0.0;
            double kD = 0.0;
            double kS = 0.4775;
            double kV = 0.0;
            double kA = 0.0;
        }

        public interface slot1 {
            LoggedNetworkNumber kP =
                    new LoggedNetworkNumber("Superstructure/Turret/Gains/kP", 150.0);
            /* 80 */ LoggedNetworkNumber kI =
                    new LoggedNetworkNumber("Superstructure/Turret/Gains/kI", 0.0);
            LoggedNetworkNumber kD = new LoggedNetworkNumber("Superstructure/Turret/Gains/kD", 3.0);
            /* 10 */ LoggedNetworkNumber kS =
                    new LoggedNetworkNumber("Superstructure/Turret/Gains/kS", 0.4775);
            LoggedNetworkNumber kV = new LoggedNetworkNumber("Superstructure/Turret/Gains/kV", 0.0);
            LoggedNetworkNumber kA = new LoggedNetworkNumber("Superstructure/Turret/Gains/kA", 0.0);
        }

        LoggedNetworkNumber kOmega =
                new LoggedNetworkNumber("Superstructure/Turret/Gains/kOmega", 3.43);
        LoggedNetworkNumber kTranslation =
                new LoggedNetworkNumber("Superstructure/Turret/Gains/kTranslation", 0.0);
    }

    interface TurretConfigs {
        TalonFXConfig TURRET_MOTOR_CONFIG =
                new TalonFXConfig()
                        .withInvertedValue(InvertedValue.Clockwise_Positive)
                        .withNeutralMode(NeutralModeValue.Brake)
                        .withSupplyCurrentLimit(80)
                        .withStatorCurrentLimitEnabled(false)
                        .withRampRate(0.0)
                        .withPIDConstants(
                                TurretGains.slot0.kP, TurretGains.slot0.kI, TurretGains.slot0.kD, 0)
                        .withFFConstants(
                                TurretGains.slot0.kS, TurretGains.slot0.kV, TurretGains.slot0.kA, 0)
                        .withStaticFeedforwardSign(StaticFeedforwardSignValue.UseClosedLoopSign, 0)
                        .withPIDConstants(0, 0, 10.0, 2)
                        .withFFConstants(
                                TurretGains.slot0.kS, TurretGains.slot0.kV, TurretGains.slot0.kA, 2)
                        .withStaticFeedforwardSign(StaticFeedforwardSignValue.UseClosedLoopSign, 2)
                        .withPIDConstants(
                                TurretGains.slot1.kP.get(),
                                TurretGains.slot1.kI.get(),
                                TurretGains.slot1.kD.get(),
                                1)
                        .withFFConstants(
                                TurretGains.slot1.kS.get(),
                                TurretGains.slot1.kV.get(),
                                TurretGains.slot1.kA.get(),
                                1)
                        .withStaticFeedforwardSign(StaticFeedforwardSignValue.UseClosedLoopSign, 1)
                        .withSensorToMechanismRatio(TurretSettings.GEAR_RATIO_MOTOR_TO_MECH)
                        .withSoftLimits(
                                false,
                                false,
                                TurretSettings.SoftwareLimit.FORWARD_MAX_ROTATIONS,
                                TurretSettings.SoftwareLimit.BACKWARDS_MAX_ROTATIONS);
        CANCoderConfig ENCODER_17T_CONFIG =
                new CANCoderConfig()
                        .withSensorDirection(SensorDirectionValue.CounterClockwise_Positive)
                        .withMagnetOffset(TurretSettings.Encoder17t.OFFSET)
                        .withAbsoluteSensorDiscontinuityPoint(1.0);

        CANCoderConfig ENCODER_18T_CONFIG =
                new CANCoderConfig()
                        .withSensorDirection(SensorDirectionValue.CounterClockwise_Positive)
                        .withMagnetOffset(TurretSettings.Encoder18t.OFFSET)
                        .withAbsoluteSensorDiscontinuityPoint(1.0);
    }

    interface TurretPorts {
        int TURRET_MOTOR = 40;
        int ENCODER_17T = 42;
        int ENCODER_18T = 41;
    }
}
