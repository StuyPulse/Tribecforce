/************************ PROJECT TRIBECBOT *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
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

    default void updateInputs(ShooterIOInputs inputs) {}

    default void applyOutputs(ShooterIOOutputs outputs) {}
}
