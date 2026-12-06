/************************ PROJECT ZIXI ************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved.*/
/* This work is licensed under the terms of the MIT license.  */
/**************************************************************/
package com.stuypulse.robot.subsystems.superstructure.hood;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Seconds;

import com.stuypulse.robot.constants.GlobalSettings;
import com.stuypulse.robot.subsystems.superstructure.hood.HoodConstants.HoodSettings;
import com.stuypulse.robot.subsystems.superstructure.hood.HoodConstants.HoodSettings.Angles;
import com.stuypulse.robot.subsystems.superstructure.hood.HoodIO.HoodIOOutputMode;
import com.stuypulse.robot.subsystems.superstructure.hood.HoodIO.HoodIOOutputs;
import com.stuypulse.robot.util.PeriodicSubsystem;
import com.stuypulse.robot.util.superstructure.InterpolationCalculator;
import com.stuypulse.robot.util.superstructure.SOTMCalculator;

import org.wpilib.command3.Command;
import org.wpilib.command3.button.CommandGamepad;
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

    private Angle driverInput;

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

        driverInput = Angles.STOW;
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
        ANALOG("Analog"),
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

    private void runHoodStop() {
        this.outputs.outputMode = HoodIOOutputMode.STOP;
    }

    private void runHoodPosition(Angle position) {
        outputs.outputMode = HoodIOOutputMode.POSITION;
        outputs.position = position;

        Angle error = inputs.motorInputs.position.minus(position);

        if (state == HoodState.SOTM || state == HoodState.FOTM) {
            atTolerance = error.abs(Degrees) < HoodSettings.HOOD_SOTM_TOLERANCE.in(Degrees);
        } else {
            atTolerance = error.abs(Degrees) < HoodSettings.HOOD_TOLERANCE.in(Degrees);
        }
    }

    private void runHoodVoltage(Voltage voltage) {
        outputs.outputMode = HoodIOOutputMode.VOLTAGE;
        outputs.voltage = voltage;
    }

    private Angle hoodAnalogToInput(CommandGamepad gamepad) {
        double hoodMin = Angles.MIN.in(Degrees);
        double hoodMax = Angles.MAX.in(Degrees);

        return Degrees.of(hoodMin + (gamepad.getLeftX() + 1.0) * ((hoodMax - hoodMin) / 2));
    }

    private boolean isStalling() {
        return hoodStallingDebouncer.calculate(
                inputs.motorInputs.statorCurrent.gt(HoodSettings.STALL_CURRENT_LIMIT));
    }

    @Override
    public void periodic() {
        io.readInputs(inputs);
        Logger.processInputs(getName(), inputs);

        if (!GlobalSettings.EnabledSubsystems.HOOD.get()) {
            runHoodStop();
            return;
        }

        switch (state) {
            case HOMING_UPPER -> {
                if (isStalling()) {
                    io.seedHoodPosition(HoodSettings.MAX_FROM_HORIZON);
                    setState(HoodState.STOW);
                } else {
                    runHoodVoltage(HoodSettings.HOOD_HOMING_VOLTAGE);
                }
            }

            case HOMING_LOWER -> {
                if (isStalling()) {
                    io.seedHoodPosition(HoodSettings.MIN_FROM_HORIZON);
                    setState(HoodState.STOW);
                } else {
                    runHoodVoltage(HoodSettings.HOOD_HOMING_VOLTAGE.unaryMinus());
                }
            }

            case STOW -> runHoodPosition(Angles.STOW);
            case FERRY -> runHoodPosition(InterpolationCalculator.getInterpolatedFerryAngle());
            case MANUAL_OVERRIDE -> runHoodPosition(Degrees.of(Angles.MANUAL_OVERRIDE.get()));
            case KB -> runHoodPosition(Angles.KB);
            case LEFT_CORNER -> runHoodPosition(Angles.LEFT_CORNER);
            case RIGHT_CORNER -> runHoodPosition(Angles.RIGHT_CORNER);
            case INTERPOLATION ->
                    runHoodPosition(InterpolationCalculator.getInterpolatedShotAngle());
            case SOTM -> runHoodPosition(SOTMCalculator.calculateHoodAngleSOTM());
            case FOTM -> runHoodPosition(SOTMCalculator.calculateHoodAngleFOTM());
            case ANALOG -> runHoodPosition(driverInput);
            case IDLE -> runHoodStop();
        }
    }

    @Override
    public void periodicAfterScheduler() {
        io.applyOutputs(outputs);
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

    public void setState(HoodState state) {
        this.state = state;
    }

    public Command homeUpper() {
        return run(coroutine -> setState(HoodState.HOMING_UPPER)).named("Home Upper");
    }

    public Command homeLower() {
        return run(coroutine -> setState(HoodState.HOMING_LOWER)).named("Home Lower");
    }

    public Command stow() {
        return run(coroutine -> setState(HoodState.STOW)).named("Stow");
    }

    public Command analog(CommandGamepad gamepad) {
        Command setState = run(coroutine -> setState(HoodState.ANALOG)).named("Set State");
        Command setInput =
                run(coroutine -> driverInput = hoodAnalogToInput(gamepad)).named("Set Input");
        return setState.andThen(setInput).named("Analog");
    }

    public Command seedUpper() {
        return run(coroutine -> io.seedHoodPosition(HoodSettings.MAX_FROM_HORIZON))
                .named("Seed Upper");
    }

    public Command seedLower() {
        return run(coroutine -> io.seedHoodPosition(HoodSettings.MIN_FROM_HORIZON))
                .named("Seed Lower");
    }
}
