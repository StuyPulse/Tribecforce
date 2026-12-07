/************************ PROJECT TRIBECBOT *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.subsystems.spindexer;

import com.stuypulse.robot.subsystems.spindexer.SpindexerConstants.SpindexerDeviceConfigs;
import com.stuypulse.robot.subsystems.spindexer.SpindexerConstants.SpindexerDeviceIds;
import com.stuypulse.robot.util.talonfx.logged.LoggedTalonFX;

import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.signals.MotorAlignmentValue;

public class SpindexerIOBase implements SpindexerIO {
    private final LoggedTalonFX leaderMotor;
    private final LoggedTalonFX followerMotor;

    private final DutyCycleOut controller;
    private final Follower followerController;

    public SpindexerIOBase(LoggedTalonFX leaderMotor, LoggedTalonFX followerMotor) {
        this.leaderMotor = leaderMotor;
        this.followerMotor = followerMotor;

        SpindexerDeviceConfigs.SPINDEXER_MOTOR_CONFIG.configure(leaderMotor);
        SpindexerDeviceConfigs.SPINDEXER_MOTOR_CONFIG.configure(followerMotor);

        this.controller = new DutyCycleOut(0).withEnableFOC(true);
        this.followerController =
                new Follower(SpindexerDeviceIds.MOTOR_LEAD, MotorAlignmentValue.Aligned);

        followerMotor.setControl(followerController);
    }

    @Override
    public void updateInputs(SpindexerIOInputs inputs) {
        leaderMotor.updateInputs(inputs.spindexerLeaderMotor);
        followerMotor.updateInputs(inputs.spindexerFollowerMotor);
    }

    @Override
    public void applyOutputs(SpindexerIOOutputs outputs) {
        switch (outputs.outputMode) {
            case STOP -> leaderMotor.stopMotor();
            case DUTY_CYCLE -> leaderMotor.setControl(controller.withOutput(outputs.dutyCycle));
        }
    }
}
