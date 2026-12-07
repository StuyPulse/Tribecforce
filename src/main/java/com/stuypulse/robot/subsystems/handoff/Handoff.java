/************************ PROJECT TRIBECBOT *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.subsystems.handoff;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Seconds;

import com.stuypulse.robot.constants.GlobalSettings;
import com.stuypulse.robot.subsystems.handoff.HandoffConstants.HandoffSettings;
import com.stuypulse.robot.subsystems.handoff.HandoffIO.HandoffIOOutputMode;
import com.stuypulse.robot.subsystems.handoff.HandoffIO.HandoffIOOutputs;
import com.stuypulse.robot.util.PeriodicSubsystem;

import org.wpilib.command3.Command;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.filter.Debouncer.DebounceType;

import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

public class Handoff extends PeriodicSubsystem {
    private final HandoffIO io;
    private final HandoffIOInputsAutoLogged inputs;
    private final HandoffIOOutputs outputs;

    @AutoLogOutput(key = "Handoff/State")
    private HandoffState state;

    private final Debouncer handoffStallingDebouncer;

    public Handoff(HandoffIO io) {
        this.io = io;
        this.inputs = new HandoffIOInputsAutoLogged();
        this.outputs = new HandoffIOOutputs();

        this.state = HandoffState.STOP;

        this.handoffStallingDebouncer =
                new Debouncer(
                        HandoffSettings.HANDOFF_STALL_DEBOUNCE.in(Seconds), DebounceType.BOTH);
    }

    public enum HandoffState {
        FOWARD,
        REVERSE,
        STOP
    }

    @Override
    public void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs("Handoff", inputs);

        if (!GlobalSettings.EnabledSubsystems.HANDOFF.get()) {
            stopHandoff();

            return;
        }

        switch (state) {
            case FOWARD -> runHandoffDutyCycle(HandoffSettings.FORWARD_DUTY_CYCLE);

            case REVERSE -> runHandoffDutyCycle(HandoffSettings.REVERSE_DUTY_CYCLE);

            case STOP -> stopHandoff();
        }
    }

    @Override
    public void periodicAfterScheduler() {
        io.applyOutputs(outputs);
    }

    private void runHandoffDutyCycle(double dutyCycle) {
        outputs.handoffMode = HandoffIOOutputMode.DUTY_CYCLE;
        outputs.handoffDutyCycle = dutyCycle;
    }

    private void stopHandoff() {
        outputs.handoffMode = HandoffIOOutputMode.STOP;
    }

    @AutoLogOutput(key = "Handoff/Is Stalling")
    public boolean isHandoffStalling() {
        return handoffStallingDebouncer.calculate(
                inputs.handoffMotorLeaderInputs.supplyCurrent.abs(Amps)
                        > HandoffSettings.HANDOFF_STALL_CURRENT_AMPS.get());
    }

    public Command commandHandoffState(HandoffState state) {
        return run(coroutine -> this.state = state)
                .named("Set " + getName() + " state to " + state);
    }
}
