/************************ PROJECT ZIXI ************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved.*/
/* This work is licensed under the terms of the MIT license.  */
/**************************************************************/
package com.stuypulse.robot.subsystems.superstructure.shooter;

import static org.wpilib.units.Units.RPM;

import com.stuypulse.robot.util.talonfx.logged.TalonFXInputs;

import org.wpilib.units.measure.AngularVelocity;

import org.littletonrobotics.junction.AutoLog;

public interface ShooterIO {
    @AutoLog
    class ShooterIOInputs {
        TalonFXInputs shooterLeaderInputs = new TalonFXInputs();
        TalonFXInputs shooterFollowerInputs = new TalonFXInputs();
    }

    enum ShooterIOOutputMode {
        STOP,
        VELOCITY;
    }

    class ShooterIOOutputs {
        ShooterIOOutputMode outputMode = ShooterIOOutputMode.STOP;
        AngularVelocity targetVelocity = RPM.zero();
    }

    public default void readInputs(ShooterIOInputs inputs) {}

    public default void applyOutputs(ShooterIOOutputs outputs) {}
}
