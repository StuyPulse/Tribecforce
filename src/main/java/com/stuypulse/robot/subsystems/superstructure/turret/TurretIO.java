/************************ PROJECT TRIBECBOT *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.subsystems.superstructure.turret;

import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.Volts;

import com.stuypulse.robot.util.talonfx.logged.TalonFXInputs;

import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Voltage;

import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.AutoLogOutput;

public interface TurretIO {
    @AutoLog
    class TurretIOInputs {
        TalonFXInputs turretMotorInputs = new TalonFXInputs();
        double turretMotorClosedLoopError = 0.0;
        Angle encoder17tPosition = Rotations.zero();
        Angle encoder18tPosition = Rotations.zero();
    }

    enum TurretOutputMode {
        STOP,
        POSITION;
    }

    class TurretIOOutputs {
        @AutoLogOutput(key = "Superstructure/Turret/Output Mode")
        TurretOutputMode outputMode = TurretOutputMode.STOP;

        @AutoLogOutput(key = "Superstructure/Turret/Target Position")
        Angle targetPosition = Rotations.zero();

        @AutoLogOutput(key = "Superstructure/Turret/Slot")
        int slot = 0;

        @AutoLogOutput(key = "Superstructure/Turret/FeedForward")
        Voltage feedForward = Volts.zero();
    }

    default void updateInputs(TurretIOInputs inputs) {}

    default void applyOutputs(TurretIOOutputs outputs) {}

    default void seedTurretAngle(Angle angle) {}
}
