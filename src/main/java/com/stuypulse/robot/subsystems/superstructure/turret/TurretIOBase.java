/************************ PROJECT ZIXI ************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved.*/
/* This work is licensed under the terms of the MIT license.  */
/**************************************************************/
package com.stuypulse.robot.subsystems.superstructure.turret;

import static org.wpilib.units.Units.Rotations;

import com.stuypulse.robot.subsystems.superstructure.turret.TurretConstants.TurretConfigs;
import com.stuypulse.robot.util.talonfx.logged.LoggedTalonFX;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.units.measure.Angle;
import org.wpilib.util.option.Option;
import org.wpilib.util.option.Some;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.hardware.CANcoder;

abstract class TurretIOBase implements TurretIO {
    private final LoggedTalonFX turretMotor;
    private final CANcoder encoder17t;
    private final CANcoder encoder18t;

    private boolean hasUsedAbsoluteEncoder;
    private boolean hasInitializedFilter;
    private Angle prevActualTargetAngle;
    private boolean isWrapping;

    private final PositionVoltage controller;

    private final StatusSignal<Double> turretMotorClosedLoopError;
    private final StatusSignal<Angle> encoder18tPos;
    private final StatusSignal<Angle> encoder17tPos;

    public TurretIOBase(LoggedTalonFX turretMotor, CANcoder encoder17t, CANcoder encoder18t) {
        this.turretMotor = turretMotor;
        this.encoder17t = encoder17t;
        this.encoder18t = encoder18t;

        this.hasUsedAbsoluteEncoder = false;
        this.hasInitializedFilter = false;
        this.prevActualTargetAngle = Rotations.zero(); // set up properly
        this.isWrapping = false;

        controller = new PositionVoltage(Rotations.zero()).withEnableFOC(true);

        turretMotorClosedLoopError = turretMotor.getClosedLoopError();
        turretMotorClosedLoopError.setUpdateFrequency(50.0);
        encoder17tPos = encoder17t.getAbsolutePosition();
        encoder18tPos = encoder18t.getAbsolutePosition();
    }

    public void zeroEncoders() {
        double encoderPos17T = encoder17tPos.getValueAsDouble();
        double encoderPos18T = encoder18tPos.getValueAsDouble();

        encoder17t
                .getConfigurator()
                .refresh(TurretConfigs.ENCODER_17T_CONFIG.getConfiguration().MagnetSensor);
        encoder18t
                .getConfigurator()
                .refresh(TurretConfigs.ENCODER_18T_CONFIG.getConfiguration().MagnetSensor);

        double currentOffset17T =
                TurretConfigs.ENCODER_17T_CONFIG.getConfiguration().MagnetSensor.MagnetOffset;
        double currentOffset18T =
                TurretConfigs.ENCODER_18T_CONFIG.getConfiguration().MagnetSensor.MagnetOffset;

        double newOffset17T = currentOffset17T - encoderPos17T;
        double newOffset18T = currentOffset18T - encoderPos18T;

        TurretConfigs.ENCODER_17T_CONFIG.withMagnetOffset(newOffset17T);
        TurretConfigs.ENCODER_18T_CONFIG.withMagnetOffset(newOffset18T);

        TurretConfigs.ENCODER_17T_CONFIG.configure(encoder17t);
        TurretConfigs.ENCODER_18T_CONFIG.configure(encoder18t);
    }

    @Override
    public void readInputs(TurretIOInputs inputs) {
        turretMotor.updateInputs(inputs.turretMotorInputs);
        BaseStatusSignal.refreshAll(turretMotorClosedLoopError, encoder17tPos, encoder18tPos);
        inputs.turretMotorClosedLoopError = turretMotorClosedLoopError.getValueAsDouble();
        inputs.encoder17tPosition = encoder17tPos.getValue();
        inputs.encoder18tPosition = encoder18tPos.getValue();
    }

    @Override
    public void applyOutputs(TurretIOOutputs outputs) {
        switch (outputs.outputMode) {
            case STOP -> turretMotor.stopMotor();
            case POSITION ->
                    turretMotor.setControl(controller.withPosition(outputs.targetPosition));
        }
        if (outputs.turretSeedAngle instanceof Some(Rotation2d seedRotation)) {
            turretMotor.setPosition(seedRotation.getRotations());
            outputs.turretSeedAngle = Option.none();
        }
    }
}
