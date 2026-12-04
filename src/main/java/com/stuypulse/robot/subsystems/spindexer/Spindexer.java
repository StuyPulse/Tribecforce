/************************ PROJECT ZIXI ************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved.*/
/* This work is licensed under the terms of the MIT license.  */
/**************************************************************/
package com.stuypulse.robot.subsystems.spindexer;

import com.stuypulse.robot.constants.GlobalSettings;
import com.stuypulse.robot.subsystems.spindexer.SpindexerConstants.SpindexerSettings;
import com.stuypulse.robot.subsystems.spindexer.SpindexerIO.SpindexerIOOutputs;
import com.stuypulse.robot.subsystems.spindexer.SpindexerIO.SpindexerOutputMode;
import com.stuypulse.robot.util.PeriodicSubsystem;

import org.wpilib.command3.Command;

import org.littletonrobotics.junction.Logger;

public class Spindexer extends PeriodicSubsystem {
    private SpindexerIO io;
    private SpindexerIOInputsAutoLogged inputs;
    private SpindexerIOOutputs outputs;
    private SpindexerState state;

    public enum SpindexerState {
        STOP,
        FORWARD,
        REVERSE
    }

    public Spindexer(SpindexerIO io) {
        this.io = io;
        this.inputs = new SpindexerIOInputsAutoLogged();
        this.outputs = new SpindexerIOOutputs();

        setState(SpindexerState.STOP);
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
