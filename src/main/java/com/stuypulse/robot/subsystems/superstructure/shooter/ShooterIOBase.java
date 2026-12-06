/************************ PROJECT ZIXI ************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved.*/
/* This work is licensed under the terms of the MIT license.  */
/**************************************************************/
package com.stuypulse.robot.subsystems.superstructure.shooter;

import com.stuypulse.robot.util.talonfx.logged.LoggedTalonFX;

import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.VelocityTorqueCurrentFOC;
import com.ctre.phoenix6.signals.MotorAlignmentValue;

abstract class ShooterIOBase implements ShooterIO {
    private final LoggedTalonFX shooterLeaderMotor;
    private final LoggedTalonFX shooterFollowerMotor;

    private final VelocityTorqueCurrentFOC velocityController;
    private final Follower followerController;

    protected ShooterIOBase(LoggedTalonFX shooterLeaderMotor, LoggedTalonFX shooterFollowerMotor) {
        this.shooterLeaderMotor = shooterLeaderMotor;
        this.shooterFollowerMotor = shooterFollowerMotor;

        this.velocityController = new VelocityTorqueCurrentFOC(0.0);
        this.followerController =
                new Follower(shooterLeaderMotor.getDeviceID(), MotorAlignmentValue.Opposed);
    }

    @Override
    public void readInputs(ShooterIOInputs inputs) {
        shooterLeaderMotor.updateInputs(inputs.shooterLeaderInputs);
        shooterFollowerMotor.updateInputs(inputs.shooterFollowerInputs);
    }

    @Override
    public void applyOutputs(ShooterIOOutputs outputs) {
        switch (outputs.outputMode) {
            case STOP -> {
                shooterLeaderMotor.stopMotor();
                shooterFollowerMotor.stopMotor();
                shooterFollowerMotor.setControl(followerController);
            }
            case VELOCITY ->
                    shooterLeaderMotor.setControl(
                            velocityController.withVelocity(outputs.targetVelocity));
        }
    }
}
