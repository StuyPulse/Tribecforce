/************************ PROJECT ZIXI ************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved.*/
/* This work is licensed under the terms of the MIT license.  */
/**************************************************************/
package com.stuypulse.robot.subsystems.superstructure.shooter;

import com.stuypulse.robot.subsystems.superstructure.shooter.ShooterConstants.ShooterSettings;
import com.stuypulse.robot.subsystems.superstructure.shooter.ShooterIO.ShooterIOOutputMode;
import com.stuypulse.robot.subsystems.superstructure.shooter.ShooterIO.ShooterIOOutputs;
import com.stuypulse.robot.util.PeriodicSubsystem;

import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.filter.Debouncer.DebounceType;
import org.wpilib.units.measure.AngularVelocity;

import org.littletonrobotics.junction.Logger;

public class Shooter extends PeriodicSubsystem {
    private final ShooterIO io;
    private final ShooterIOInputsAutoLogged inputs;
    private final ShooterIOOutputs outputs;

    private final Debouncer currentlyShooting;

    public Shooter(ShooterIO io) {
        this.io = io;
        this.inputs = new ShooterIOInputsAutoLogged();
        this.outputs = new ShooterIOOutputs();

        this.currentlyShooting = new Debouncer(2.0, DebounceType.FALLING);
    }

    // STATE - HANDLED BY SUPERSTRUCTURE?

    // EXPOSED INPUT
    public AngularVelocity getShooterVelocity() {
        return inputs.shooterLeaderInputs.velocity;
    }

    public boolean isCurrentlyShooting() {
        return currentlyShooting.calculate(
                inputs.shooterFollowerInputs.statorCurrent.gt(ShooterSettings.IS_SHOOTING_CURRENT));
    }

    // OUTPUT MANAGEMENT

    public void runTargetVelocity(AngularVelocity velocity) {
        this.outputs.outputMode = ShooterIOOutputMode.VELOCITY;
        this.outputs.targetVelocity = velocity;
    }

    @Override
    public void periodic() {
        io.readInputs(inputs);
        Logger.processInputs(getName(), inputs);
    }
}
