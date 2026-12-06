/************************ PROJECT ZIXI ************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved.*/
/* This work is licensed under the terms of the MIT license.  */
/**************************************************************/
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

    @AutoLogOutput(key = "States/Hood")
    private HoodState state;

    private final Debouncer hoodStallingDebouncer;
    private final Debouncer hoodAtToleranceDebouncer;

    private boolean atTolerance;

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
        atTolerance = false;
    }

    public enum HoodState {
        STOW("Stow"),
        FERRY("Ferry"),
        MANUAL_OVERRIDE("ManualOveride"),
        KB("Kitbot"),
        LEFT_CORNER("LeftCorner"),
        RIGHT_CORNER("RightCorner"),
        INTERPOLATION("Interpolation"),
        SOTM("SOTM"),
        FOTM("FOTM"),
        HOMING_UPPER("HomingUpper"),
        HOMING_LOWER("HomingLower"),
        IDLE("Idle");

        private String name;

        private HoodState(String name) {
            this.name = name;
        }

        @Override
        public String toString() {
            return this.name;
        }
    }

    public HoodState getState() {
        return this.state;
    }

    public void setState(HoodState state) {
        this.state = state;
    }

    // EXPOSED INPUT

    public boolean isStalling() {
        return hoodStallingDebouncer.calculate(
                inputs.motorInputs.statorCurrent.gt(HoodSettings.STALL_CURRENT_LIMIT));
    }

    public boolean readyToShoot() {
        return hoodAtToleranceDebouncer.calculate(atTolerance);
    }

    public boolean atTolerance() {
        return atTolerance;
    }

    public Angle getHoodAngle() {
        return inputs.motorInputs.position;
    }

    // IO MANAGEMENT

    public void seedHoodPosition(Angle position) {
        io.seedHoodPosition(position);
    }

    public void runHoodStop() {
        this.outputs.outputMode = HoodIOOutputMode.STOP;
    }

    public void runHoodPosition(Angle position) {
        outputs.outputMode = HoodIOOutputMode.POSITION;
        outputs.position = position;

        Angle error = inputs.motorInputs.position.minus(position);

        if (state == HoodState.SOTM || state == HoodState.FOTM) {
            atTolerance = error.abs(Degrees) < HoodSettings.HOOD_SOTM_TOLERANCE.in(Degrees);
        } else {
            atTolerance = error.abs(Degrees) < HoodSettings.HOOD_TOLERANCE.in(Degrees);
        }
    }

    public void runHoodVoltage(Voltage voltage) {
        outputs.outputMode = HoodIOOutputMode.VOLTAGE;
        outputs.voltage = voltage;
    }

    @Override
    public void periodic() {
        io.readInputs(inputs);
        Logger.processInputs(getName(), inputs);
    }

    @Override
    public void periodicAfterScheduler() {
        io.applyOutputs(outputs);
    }
}
