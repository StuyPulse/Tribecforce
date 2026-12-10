/************************ PROJECT TRIBECBOT *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.subsystems.superstructure.hood;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Seconds;

import com.stuypulse.robot.subsystems.superstructure.hood.HoodConstants.HoodSettings;
import com.stuypulse.robot.subsystems.superstructure.hood.HoodIO.HoodIOOutputMode;
import com.stuypulse.robot.subsystems.superstructure.hood.HoodIO.HoodIOOutputs;
import com.stuypulse.robot.util.PeriodicSubsystem;

import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.filter.Debouncer.DebounceType;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Voltage;

import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

public class Hood extends PeriodicSubsystem {
    private final HoodIO io;
    private final HoodIOInputsAutoLogged inputs;
    private final HoodIOOutputs outputs;

    private HoodState state;

    private final Debouncer hoodStallingDebouncer;
    private final Debouncer hoodAtToleranceDebouncer;

    private boolean hasUsedAbsoluteEncoder = false;

    public Hood(HoodIO io) {
        this.io = io;
        this.inputs = new HoodIOInputsAutoLogged();
        this.outputs = new HoodIOOutputs();

        this.state = HoodState.STOW;

        hoodStallingDebouncer =
                new Debouncer(HoodSettings.STALL_DEBOUNCE.in(Seconds), DebounceType.BOTH);
        hoodAtToleranceDebouncer =
                new Debouncer(
                        HoodSettings.HOOD_AT_TOLERANCE_DEBOUNCE.in(Seconds), DebounceType.BOTH);
    }

    // STATE

    public enum HoodState {
        STOW,
        FERRY,
        MANUAL_OVERRIDE,
        KB,
        LEFT_CORNER,
        RIGHT_CORNER,
        INTERPOLATION,
        SOTM,
        FOTM,
        HOMING_UPPER,
        HOMING_LOWER,
        IDLE;
    }

    @AutoLogOutput(key = "Superstructure/Hood/State")
    public HoodState getState() {
        return this.state;
    }

    public void setState(HoodState state) {
        this.state = state;
    }

    // IO GETTERS

    public Angle getHoodAngle() {
        return inputs.motorInputs.position;
    }

    @AutoLogOutput(key = "Superstructure/Hood/Stalling")
    public boolean isStalling() {
        return hoodStallingDebouncer.calculate(
                inputs.motorInputs.statorCurrent.gt(HoodSettings.STALL_CURRENT_LIMIT));
    }

    @AutoLogOutput(key = "Superstructure/Hood/Ready To Shoot")
    public boolean readyToShoot() {
        double errorDegrees =
                inputs.motorInputs.position.in(Degrees) - outputs.targetPosition.in(Degrees);
        double toleranceDegrees =
                switch (state) {
                    case SOTM, FOTM -> HoodSettings.HOOD_SOTM_TOLERANCE.in(Degrees);
                    default -> HoodSettings.HOOD_TOLERANCE.in(Degrees);
                };
        return hoodAtToleranceDebouncer.calculate(Math.abs(errorDegrees) < toleranceDegrees);
    }

    // IO SETTERS

    public void runHoodStop() {
        this.outputs.outputMode = HoodIOOutputMode.STOP;
    }

    public void runHoodPosition(Angle position) {
        outputs.outputMode = HoodIOOutputMode.POSITION;
        outputs.targetPosition = position;
    }

    public void runHoodVoltage(Voltage voltage) {
        outputs.outputMode = HoodIOOutputMode.VOLTAGE;
        outputs.voltage = voltage;
    }

    public void seedHoodAtUpperHardStop() {
        io.seedHoodPosition(HoodSettings.MAX_FROM_HORIZON);
    }

    public void seedHoodAtLowerHardStop() {
        io.seedHoodPosition(HoodSettings.MIN_FROM_HORIZON);
    }

    // IO

    @Override
    public void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs(getName(), inputs);

        // the hood sits on the lower hard stop at power-up
        if (!hasUsedAbsoluteEncoder) {
            seedHoodAtLowerHardStop();
            hasUsedAbsoluteEncoder = true;
        }
    }

    @Override
    public void periodicAfterScheduler() {
        io.applyOutputs(outputs);
    }
}
