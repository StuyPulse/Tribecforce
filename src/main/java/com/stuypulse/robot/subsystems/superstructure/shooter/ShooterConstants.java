/************************ PROJECT TRIBECBOT *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.subsystems.superstructure.shooter;

import static org.wpilib.units.Units.*;

import com.stuypulse.robot.util.talonfx.config.TalonFXConfig;

import org.wpilib.units.measure.*;

import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

public interface ShooterConstants {
    interface ShooterSettings {
        Current IS_SHOOTING_CURRENT = Amps.of(25.0);

        double GEAR_RATIO = 1.0;
        Distance FLYWHEEL_RADIUS = Inches.of(3.965 / 2.0);

        MomentOfInertia MOI = KilogramSquareMeters.of(0.05);

        Time IS_SHOOTING_DEBOUNCE = Seconds.of(2);
        Time READY_TO_SHOOT_DEBOUNCE = Milliseconds.of(50);

        interface Setpoints {
            LoggedNetworkNumber MANUAL_OVERRIDE =
                    new LoggedNetworkNumber(
                            "Tuning/InterpolationTesting/Shoot State Target RPM", 3863.0);

            AngularVelocity REVERSE = RPM.zero();
            AngularVelocity KB = RPM.of(2675.0);
            AngularVelocity LEFT_CORNER = RPM.of(3650.0);
            AngularVelocity RIGHT_CORNER = RPM.of(3650.0);
        }
    }

    interface ShooterGains {
        double kP = 10.5;
        double kI = 0.0;
        double kD = 0.0;

        double kS = 2.47;
        double kV = 0.01775;
        double kA = 0.0;
    }

    interface ShooterConfigs {
        TalonFXConfig SHOOTER_MOTOR_CONFIG =
                new TalonFXConfig()
                        .withInvertedValue(InvertedValue.CounterClockwise_Positive)
                        .withNeutralMode(NeutralModeValue.Coast)
                        .withSupplyCurrentLimitEnabled(false)
                        .withStatorCurrentLimitEnabled(false)
                        .withPIDConstants(ShooterGains.kP, ShooterGains.kI, ShooterGains.kD, 0)
                        .withFFConstants(ShooterGains.kS, ShooterGains.kV, ShooterGains.kA, 0)
                        .withSensorToMechanismRatio(ShooterSettings.GEAR_RATIO)
                        .withStatorCurrentLimit(140)
                        .withStatorCurrentLimitEnabled(false)
                        .withSupplyCurrentLimit(100)
                        .withSupplyCurrentLimitEnabled(true)
                        .withLowerLimitSupplyCurrent(60, 1);
    }

    interface ShooterPorts {
        int MOTOR_LEAD = 47;
        int MOTOR_FOLLOW = 46;
    }
}
