/************************ PROJECT ZIXI ************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved.*/
/* This work is licensed under the terms of the MIT license.  */
/**************************************************************/
package com.stuypulse.robot.subsystems.superstructure.hood;

import static org.wpilib.units.Units.Volts;

import org.wpilib.units.measure.Angle;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.stuypulse.robot.subsystems.superstructure.hood.HoodConstants.HoodConfigs;
import com.stuypulse.robot.subsystems.superstructure.hood.HoodConstants.HoodSettings;
import com.stuypulse.robot.util.talonfx.logged.LoggedTalonFX;

abstract class HoodIOBase implements HoodIO {
    private final LoggedTalonFX hoodMotor;

    private final PositionVoltage controller;
    private final VoltageOut homingUpperController;
    private final VoltageOut homingLowerController;

    private boolean hasUsedAbsoluteEncoder;

    private final StatusSignal<Double> hoodMotorClosedLoopError;

    public HoodIOBase(LoggedTalonFX hoodMotor) {
        this.hoodMotor = hoodMotor;

        HoodConfigs.HOOD_MOTOR_CONFIG.configure(hoodMotor);

        controller = new PositionVoltage(0).withEnableFOC(true);
        homingUpperController = new VoltageOut(0).withIgnoreSoftwareLimits(true);
        homingLowerController = new VoltageOut(0).withIgnoreSoftwareLimits(true);

        hasUsedAbsoluteEncoder = false;

        hoodMotorClosedLoopError = hoodMotor.getClosedLoopError();
        hoodMotorClosedLoopError.setUpdateFrequency(50.0);
    }

    @Override
    public void readInputs(HoodIOInputs inputs) {
        // the hood sits on the lower hard stop at power-up
        if (!hasUsedAbsoluteEncoder) {
            seedHoodAtLowerHardStop();
            hasUsedAbsoluteEncoder = true;
        }

        hoodMotor.updateInputs(inputs.motorInputs);
        BaseStatusSignal.refreshAll(hoodMotorClosedLoopError);

        inputs.hoodMotorClosedLoopError = hoodMotorClosedLoopError.getValueAsDouble();
    }

    @Override
    public void applyOutputs(HoodIOOutputs outputs) {
        switch (outputs.outputMode) {
            case POSITION ->
                    hoodMotor.setControl(controller.withPosition(outputs.position));

            // positive voltage drives toward the upper stop, negative toward the lower stop
            case VOLTAGE -> {
                if (outputs.voltage.in(Volts) >= 0) {
                    hoodMotor.setControl(homingUpperController.withOutput(outputs.voltage));
                } else {
                    hoodMotor.setControl(homingLowerController.withOutput(outputs.voltage));
                }
            }

            case STOP -> hoodMotor.stopMotor();
        }
    }

    @Override
    public void seedHoodPosition(Angle position) {
        hoodMotor.setPosition(position);
    }

    public void seedHoodAtUpperHardStop() {
        seedHoodPosition(HoodSettings.MAX_FROM_HORIZON);
    }

    public void seedHoodAtLowerHardStop() {
        seedHoodPosition(HoodSettings.MIN_FROM_HORIZON);
    }
}
