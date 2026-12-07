/************************ PROJECT TRIBECBOT *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.subsystems.intake;

import com.stuypulse.robot.subsystems.intake.IntakeConstants.IntakeDeviceConfigs;
import com.stuypulse.robot.util.talonfx.logged.LoggedTalonFX;

import org.wpilib.units.measure.Angle;

import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.TorqueCurrentFOC;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.signals.MotorAlignmentValue;

public abstract class IntakeIOBase implements IntakeIO {
    private final LoggedTalonFX pivotMotor;
    private final LoggedTalonFX rollerLeader;
    private final LoggedTalonFX rollerFollower;

    private final PositionVoltage pivotPositionController;
    private final TorqueCurrentFOC pivotTorqueCurrentController;
    private final Follower follower;
    private final VoltageOut pivotVoltageController;
    private final DutyCycleOut rollerController;

    protected IntakeIOBase(
            LoggedTalonFX pivotMotor, LoggedTalonFX rollerLeader, LoggedTalonFX rollerFollower) {
        this.pivotMotor = pivotMotor;
        this.rollerLeader = rollerLeader;
        this.rollerFollower = rollerFollower;

        IntakeDeviceConfigs.PIVOT.configure(pivotMotor);
        IntakeDeviceConfigs.ROLLERS.configure(rollerLeader);
        IntakeDeviceConfigs.ROLLERS.configure(rollerFollower);

        pivotPositionController = new PositionVoltage(0).withEnableFOC(true);
        pivotTorqueCurrentController = new TorqueCurrentFOC(0);
        follower = new Follower(rollerLeader.getDeviceID(), MotorAlignmentValue.Opposed);
        pivotVoltageController = new VoltageOut(0).withEnableFOC(true);
        rollerController = new DutyCycleOut(0).withEnableFOC(true);

        this.rollerFollower.setControl(follower);
    }

    @Override
    public void updateInputs(IntakeIOInputs inputs) {
        pivotMotor.updateInputs(inputs.pivotInputs);
        rollerLeader.updateInputs(inputs.leftMotorInputs);
        rollerFollower.updateInputs(inputs.rightMotorInputs);
    }

    @Override
    public void applyOutputs(IntakeIOOutputs outputs) {
        switch (outputs.pivotMode) {
            case POSITION ->
                    pivotMotor.setControl(
                            pivotPositionController.withPosition(outputs.pivotTargetPosition));

            case VOLTAGE ->
                    pivotMotor.setControl(
                            pivotVoltageController.withOutput(outputs.pivotTargetVoltage));

            case TORQUE_CURRENT ->
                    pivotMotor.setControl(
                            pivotTorqueCurrentController.withOutput(outputs.pivotTargetCurrent));

            case STOP -> pivotMotor.stopMotor();
        }

        switch (outputs.rollerMode) {
            case DUTY_CYCLE ->
                    rollerLeader.setControl(
                            rollerController.withOutput(outputs.rollerTargetDutyCycle));

            case STOP -> rollerLeader.stopMotor();
        }
    }

    @Override
    public void seedPivot(Angle position) {
        pivotMotor.setPosition(position);
    }
}
