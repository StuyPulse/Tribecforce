/************************ PROJECT TRIBECBOT *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.subsystems.superstructure.shooter;

import com.stuypulse.robot.util.talonfx.logged.LoggedTalonFX;

import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.VelocityTorqueCurrentFOC;
import com.ctre.phoenix6.signals.MotorAlignmentValue;

abstract class ShooterIOBase implements ShooterIO {
    private final LoggedTalonFX shooterLeaderMotor;
    private final LoggedTalonFX shooterFollowerMotor;

    private final VelocityTorqueCurrentFOC velocityController;

    protected ShooterIOBase(LoggedTalonFX shooterLeaderMotor, LoggedTalonFX shooterFollowerMotor) {
        this.shooterLeaderMotor = shooterLeaderMotor;
        this.shooterFollowerMotor = shooterFollowerMotor;

        shooterFollowerMotor.setControl(
                new Follower(shooterLeaderMotor.getDeviceID(), MotorAlignmentValue.Opposed));

        this.velocityController = new VelocityTorqueCurrentFOC(0.0);
    }

    @Override
    public void updateInputs(ShooterIOInputs inputs) {
        shooterLeaderMotor.updateInputs(inputs.shooterLeaderInputs);
        shooterFollowerMotor.updateInputs(inputs.shooterFollowerInputs);
    }

    @Override
    public void applyOutputs(ShooterIOOutputs outputs) {
        switch (outputs.outputMode) {
            case STOP -> shooterLeaderMotor.stopMotor();
            case VELOCITY ->
                    shooterLeaderMotor.setControl(
                            velocityController.withVelocity(outputs.targetVelocity));
        }
    }
}
