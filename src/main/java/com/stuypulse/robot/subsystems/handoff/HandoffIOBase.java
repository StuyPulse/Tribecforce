/************************ PROJECT ZIXI ************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved.*/
/* This work is licensed under the terms of the MIT license.  */
/**************************************************************/
package com.stuypulse.robot.subsystems.handoff;

import com.stuypulse.robot.subsystems.handoff.HandoffConstants.HandoffMotorConfigs;
import com.stuypulse.robot.util.talonfx.logged.LoggedTalonFX;

import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.Follower;

import com.ctre.phoenix6.signals.MotorAlignmentValue;

public abstract class HandoffIOBase implements HandoffIO {
    private final LoggedTalonFX handoffMotorLeader;
    private final LoggedTalonFX handoffMotorFollower;

    private final DutyCycleOut controller;
    private final Follower follower;

    public HandoffIOBase(LoggedTalonFX handoffMotorLeader, LoggedTalonFX handoffMotorFollower) {
        this.handoffMotorLeader = handoffMotorLeader;
        this.handoffMotorFollower = handoffMotorFollower;

        HandoffMotorConfigs.HANDOFF_MOTOR_CONFIG.configure(handoffMotorLeader);
        HandoffMotorConfigs.HANDOFF_MOTOR_CONFIG.configure(handoffMotorFollower);

        controller = new DutyCycleOut(0).withEnableFOC(true);
        follower = new Follower(handoffMotorLeader.getDeviceID(), MotorAlignmentValue.Opposed);

        handoffMotorFollower.setControl(follower);

      
    }

    @Override
    public void updateInputs(HandoffIOInputs inputs) {
        handoffMotorLeader.updateInputs(inputs.handoffMotorLeaderInputs);
        handoffMotorFollower.updateInputs(inputs.handoffMotorFollowerInputs);
    }

    @Override
    public void applyOutputs(HandoffIOOutputs outputs) {
        switch (outputs.handoffMode) {
            case DUTY_CYCLE -> {
                handoffMotorLeader.setControl(controller.withOutput(outputs.handoffDutyCycle));
            }

            case STOP -> {
                handoffMotorLeader.stopMotor();
                handoffMotorFollower.stopMotor();
                handoffMotorFollower.setControl(follower);
            }
        }
    }
}
