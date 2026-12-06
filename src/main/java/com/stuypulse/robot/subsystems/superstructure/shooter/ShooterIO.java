/************************ PROJECT ZIXI ************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved.*/
/* This work is licensed under the terms of the MIT license.  */
/**************************************************************/
package com.stuypulse.robot.subsystems.superstructure.shooter;

import static org.wpilib.units.Units.RPM;

import com.stuypulse.robot.util.talonfx.logged.TalonFXInputs;

import org.wpilib.units.measure.AngularVelocity;

import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.AutoLogOutput;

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
        @AutoLogOutput(key = "Superstructure/Shooter/Output Mode")
        ShooterIOOutputMode outputMode = ShooterIOOutputMode.STOP;
        @AutoLogOutput(key = "Superstructure/Shooter/Target Velocity")
        AngularVelocity targetVelocity = RPM.zero();
    }

    public default void readInputs(ShooterIOInputs inputs) {}

    public default void applyOutputs(ShooterIOOutputs outputs) {}
}
