/************************ PROJECT TRIBECBOT *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.subsystems.superstructure.shooter;

import static org.wpilib.units.Units.RPM;
import static org.wpilib.units.Units.Seconds;

import com.stuypulse.robot.subsystems.superstructure.SuperstructureSettings;
import com.stuypulse.robot.subsystems.superstructure.shooter.ShooterConstants.ShooterSettings;
import com.stuypulse.robot.subsystems.superstructure.shooter.ShooterIO.ShooterIOOutputMode;
import com.stuypulse.robot.subsystems.superstructure.shooter.ShooterIO.ShooterIOOutputs;
import com.stuypulse.robot.util.PeriodicSubsystem;

import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.filter.Debouncer.DebounceType;
import org.wpilib.units.measure.AngularVelocity;

import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

public class Shooter extends PeriodicSubsystem {
    private final ShooterIO io;
    private final ShooterIOInputsAutoLogged inputs;
    private final ShooterIOOutputs outputs;

    private final Debouncer currentlyShooting;
    private final Debouncer readyToShoot;

    private ShooterState state;

    public Shooter(ShooterIO io) {
        this.io = io;
        this.inputs = new ShooterIOInputsAutoLogged();
        this.outputs = new ShooterIOOutputs();

        this.currentlyShooting =
                new Debouncer(
                        ShooterSettings.IS_SHOOTING_DEBOUNCE.in(Seconds), DebounceType.FALLING);
        this.readyToShoot =
                new Debouncer(
                        ShooterSettings.READY_TO_SHOOT_DEBOUNCE.in(Seconds), DebounceType.BOTH);

        this.state = ShooterState.STOP;
    }

    // STATE

    public enum ShooterState {
        STOP,
        MANUAL_OVERRIDE,
        FERRY,
        REVERSE,
        KB,
        LEFT_CORNER,
        RIGHT_CORNER,
        INTERPOLATION,
        SOTM,
        FOTM;
    }

    @AutoLogOutput(key = "Superstructure/Shooter/State")
    public ShooterState getState() {
        return this.state;
    }

    public void setState(ShooterState state) {
        this.state = state;
    }

    // IO GETTERS

    public AngularVelocity getShooterVelocity() {
        return inputs.shooterLeaderInputs.velocity;
    }

    @AutoLogOutput(key = "Superstructure/Shooter/Is Shooting")
    public boolean isCurrentlyShooting() {
        return currentlyShooting.calculate(
                inputs.shooterFollowerInputs.statorCurrent.gt(ShooterSettings.IS_SHOOTING_CURRENT));
    }

    @AutoLogOutput(key = "Superstructure/Shooter/Ready To Shoot")
    public boolean readyToShoot() {
        double error = inputs.shooterLeaderInputs.velocity.in(RPM) - outputs.targetVelocity.in(RPM);

        double toleranceHigh =
                switch (state) {
                    case SOTM -> SuperstructureSettings.SHOOTER_SOTM_TOLERANCE_RPM_HIGH;
                    case FOTM -> SuperstructureSettings.SHOOTER_FOTM_TOLERANCE_RPM_HIGH;
                    default -> SuperstructureSettings.SHOOTER_TOLERANCE_RPM_HIGH;
                };

        double toleranceLow =
                switch (state) {
                    case SOTM -> SuperstructureSettings.SHOOTER_SOTM_TOLERANCE_RPM_LOW;
                    case FOTM -> SuperstructureSettings.SHOOTER_FOTM_TOLERANCE_RPM_LOW;
                    default -> SuperstructureSettings.SHOOTER_TOLERANCE_RPM_LOW;
                };

        return readyToShoot.calculate(error > -toleranceLow && error < toleranceHigh);
    }

    // IO SETTERS

    public void runShooterStop() {
        this.outputs.outputMode = ShooterIOOutputMode.STOP;
    }

    public void runTargetVelocity(AngularVelocity velocity) {
        this.outputs.outputMode = ShooterIOOutputMode.VELOCITY;
        this.outputs.targetVelocity = velocity;
    }

    // IO

    @Override
    public void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs(getName(), inputs);
    }

    @Override
    public void periodicAfterScheduler() {
        io.applyOutputs(outputs);
    }
}
