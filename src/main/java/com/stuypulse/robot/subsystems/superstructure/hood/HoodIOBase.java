/************************ PROJECT TRIBECBOT *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.subsystems.superstructure.hood;

import static org.wpilib.units.Units.Volts;

import com.stuypulse.robot.subsystems.superstructure.hood.HoodConstants.HoodConfigs;
import com.stuypulse.robot.subsystems.superstructure.hood.HoodConstants.HoodSettings;
import com.stuypulse.robot.util.talonfx.logged.LoggedTalonFX;

import org.wpilib.units.measure.Angle;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VoltageOut;

abstract class HoodIOBase implements HoodIO {
    private final LoggedTalonFX hoodMotor;

    private final PositionVoltage controller;
    private final VoltageOut homingController;
    private final StatusSignal<Double> hoodMotorClosedLoopError;

    public HoodIOBase(LoggedTalonFX hoodMotor) {
        this.hoodMotor = hoodMotor;

        HoodConfigs.HOOD_MOTOR_CONFIG.configure(hoodMotor);

        controller = new PositionVoltage(0).withEnableFOC(true);
        homingController =
                new VoltageOut(HoodSettings.HOOD_HOMING_VOLTAGE.unaryMinus())
                        .withIgnoreSoftwareLimits(true)
                        .withEnableFOC(true);

        hoodMotorClosedLoopError = hoodMotor.getClosedLoopError();
        hoodMotorClosedLoopError.setUpdateFrequency(50.0);
    }

    @Override
    public void updateInputs(HoodIOInputs inputs) {
        hoodMotor.updateInputs(inputs.motorInputs);
        BaseStatusSignal.refreshAll(hoodMotorClosedLoopError);

        inputs.hoodMotorClosedLoopError = hoodMotorClosedLoopError.getValueAsDouble();
    }

    @Override
    public void applyOutputs(HoodIOOutputs outputs) {
        switch (outputs.outputMode) {
            case POSITION -> hoodMotor.setControl(controller.withPosition(outputs.targetPosition));

            // positive voltage drives toward the upper stop, negative toward the lower stop
            case VOLTAGE -> {
                if (outputs.voltage.in(Volts) >= 0) {
                    hoodMotor.setControl(
                            homingController.withOutput(
                                    HoodSettings.HOOD_HOMING_VOLTAGE.unaryMinus()));
                } else {
                    hoodMotor.setControl(
                            homingController.withOutput(HoodSettings.HOOD_HOMING_VOLTAGE));
                }
            }

            case STOP -> hoodMotor.stopMotor();
        }
    }

    @Override
    public void seedHoodPosition(Angle position) {
        hoodMotor.setPosition(position);
    }
}
