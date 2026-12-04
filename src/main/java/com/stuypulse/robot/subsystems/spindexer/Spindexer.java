/************************ PROJECT ZIXI ************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved.*/
/* This work is licensed under the terms of the MIT license.  */
/**************************************************************/
package com.stuypulse.robot.subsystems.spindexer;

import static org.wpilib.units.Units.Seconds;

import com.stuypulse.robot.constants.GlobalSettings;
import com.stuypulse.robot.subsystems.spindexer.SpindexerConstants.SpindexerSettings;
import com.stuypulse.robot.subsystems.spindexer.SpindexerIO.SpindexerIOOutputs;
import com.stuypulse.robot.subsystems.spindexer.SpindexerIO.SpindexerOutputMode;
import com.stuypulse.robot.util.PeriodicSubsystem;

import org.wpilib.command3.Command;
import org.wpilib.math.filter.Debouncer;

import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

public class Spindexer extends PeriodicSubsystem {
    private SpindexerIO io;
    private SpindexerIOInputsAutoLogged inputs;
    private SpindexerIOOutputs outputs;
    private SpindexerState state;

    private Debouncer isStallingDebouncer;

    public enum SpindexerState {
        STOP,
        FORWARD,
        REVERSE
    }

    public Spindexer(SpindexerIO io) {
        this.io = io;
        this.inputs = new SpindexerIOInputsAutoLogged();
        this.outputs = new SpindexerIOOutputs();

        this.isStallingDebouncer = new Debouncer(SpindexerSettings.STALL_DEBOUNCE.in(Seconds));

        setState(SpindexerState.STOP);
    }

    @AutoLogOutput(key = "Spindexer/Is Stalling")
    public boolean isStalling() {
        return isStallingDebouncer.calculate(
                inputs.spindexerLeaderMotor.supplyCurrent.gt(SpindexerSettings.STALL_CURRENT_LIMIT)
                        || inputs.spindexerFollowerMotor.supplyCurrent.gt(
                                SpindexerSettings.STALL_CURRENT_LIMIT));
    }

    private void setState(SpindexerState state) {
        this.state = state;
    }

    public SpindexerState getState() {
        return state;
    }

    private void stopMotors() {
        outputs.outputMode = SpindexerOutputMode.STOP;
    }

    private void runDutyCycle(double dutyCycle) {
        outputs.outputMode = SpindexerOutputMode.DUTY_CYCLE;
        outputs.dutyCycle = dutyCycle;
    }

    @Override
    public void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs("Spindexer", inputs);

        if (!GlobalSettings.EnabledSubsystems.SPINDEXER.get()) {
            stopMotors();
            return;
        }

        switch (state) {
            case STOP -> stopMotors();
            case FORWARD -> runDutyCycle(SpindexerSettings.FORWARD_DUTY_CYCLE);
            case REVERSE -> runDutyCycle(SpindexerSettings.REVERSE_DUTY_CYCLE);
        }
    }

    @Override
    public void periodicAfterScheduler() {
        io.applyOutputs(outputs);
    }

    public Command stop() {
        return run(c -> setState(SpindexerState.STOP)).named("Stop Spindexer");
    }

    public Command runForward() {
        return run(c -> setState(SpindexerState.FORWARD)).named("Run Spindexer Forward");
    }

    public Command runReverse() {
        return run(c -> setState(SpindexerState.REVERSE)).named("Run Spindexer Reverse");
    }
}
