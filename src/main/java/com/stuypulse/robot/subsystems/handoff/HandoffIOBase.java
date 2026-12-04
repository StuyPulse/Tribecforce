/************************ PROJECT ZIXI ************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved.*/
/* This work is licensed under the terms of the MIT license.  */
/**************************************************************/
package com.stuypulse.robot.subsystems.handoff;

import com.stuypulse.robot.subsystems.handoff.HandoffConstants.HandoffMotorConfigs;

import org.wpilib.units.measure.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;

public abstract class HandoffIOBase implements HandoffIO {
    private final TalonFX handoffMotorLeader;
    private final TalonFX handoffMotorFollower;

    private final DutyCycleOut controller;
    private final Follower follower;

    private final StatusSignal<Current> motorLeaderSupplyCurrent;
    private final StatusSignal<Current> motorLeaderStatorCurrent;
    private final StatusSignal<Temperature> motorLeaderTemperature;
    private final StatusSignal<AngularVelocity> motorLeaderVelocity;
    private final StatusSignal<Voltage> motorLeaderAppliedVoltage;

    private final StatusSignal<Current> motorFollowerSupplyCurrent;
    private final StatusSignal<Current> motorFollowerStatorCurrent;
    private final StatusSignal<Temperature> motorFollowerTemperature;
    private final StatusSignal<AngularVelocity> motorFollowerVelocity;
    private final StatusSignal<Voltage> motorFollowerAppliedVoltage;

    public HandoffIOBase(TalonFX handoffMotorLeader, TalonFX handoffMotorFollower) {
        this.handoffMotorLeader = handoffMotorLeader;
        this.handoffMotorFollower = handoffMotorFollower;

        HandoffMotorConfigs.HANDOFF_MOTOR_CONFIG.configure(handoffMotorLeader);
        HandoffMotorConfigs.HANDOFF_MOTOR_CONFIG.configure(handoffMotorFollower);

        controller = new DutyCycleOut(0).withEnableFOC(true);
        follower = new Follower(handoffMotorLeader.getDeviceID(), MotorAlignmentValue.Opposed);

        handoffMotorFollower.setControl(follower);

        motorLeaderSupplyCurrent = handoffMotorLeader.getSupplyCurrent();
        motorLeaderStatorCurrent = handoffMotorLeader.getStatorCurrent();
        motorLeaderTemperature = handoffMotorLeader.getDeviceTemp();
        motorLeaderVelocity = handoffMotorLeader.getVelocity();
        motorLeaderAppliedVoltage = handoffMotorLeader.getMotorVoltage();

        motorFollowerSupplyCurrent = handoffMotorFollower.getSupplyCurrent();
        motorFollowerStatorCurrent = handoffMotorFollower.getStatorCurrent();
        motorFollowerTemperature = handoffMotorFollower.getDeviceTemp();
        motorFollowerVelocity = handoffMotorFollower.getVelocity();
        motorFollowerAppliedVoltage = handoffMotorFollower.getMotorVoltage();
    }

    @Override
    public void updateInputs(HandoffIOInputs inputs) {
        BaseStatusSignal.refreshAll(
                motorLeaderSupplyCurrent,
                motorLeaderStatorCurrent,
                motorLeaderTemperature,
                motorLeaderVelocity,
                motorLeaderAppliedVoltage,
                motorFollowerSupplyCurrent,
                motorFollowerStatorCurrent,
                motorFollowerTemperature,
                motorFollowerVelocity,
                motorFollowerAppliedVoltage);

        inputs.motorLeadSupplyCurrent = motorLeaderSupplyCurrent.getValue();
        inputs.motorLeadStatorCurrent = motorLeaderStatorCurrent.getValue();
        inputs.motorLeadTemperature = motorLeaderTemperature.getValue();
        inputs.motorLeadVelocity = motorLeaderVelocity.getValue();
        inputs.motorLeadAppliedVoltage = motorLeaderAppliedVoltage.getValue();

        inputs.motorFollowSupplyCurrent = motorFollowerSupplyCurrent.getValue();
        inputs.motorFollowStatorCurrent = motorFollowerStatorCurrent.getValue();
        inputs.motorFollowTemperature = motorFollowerTemperature.getValue();
        inputs.motorFollowVelocity = motorFollowerVelocity.getValue();
        inputs.motorFollowAppliedVoltage = motorFollowerAppliedVoltage.getValue();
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
