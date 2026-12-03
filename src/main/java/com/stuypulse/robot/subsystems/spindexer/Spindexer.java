package com.stuypulse.robot.subsystems.spindexer;

import org.littletonrobotics.junction.Logger;

import com.stuypulse.robot.subsystems.spindexer.SpindexerIO.SpindexerIOInputs;
import com.stuypulse.robot.subsystems.spindexer.SpindexerIO.SpindexerIOOutputs;
import com.stuypulse.robot.util.PeriodicSubsystem;

public class Spindexer extends PeriodicSubsystem {
    private SpindexerIO io;
    private SpindexerIOInputsAutoLogged inputs;
    private SpindexerIOOutputs outputs;

    public Spindexer(SpindexerIO io) {
        this.io = io;
        this.inputs = new SpindexerIOInputsAutoLogged();
        this.outputs = new SpindexerIOOutputs();
    }


    @Override
    public void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs("Spindexer", inputs);
    }

    @Override
    public void periodicAfterScheduler() {
        io.applyOutputs(outputs);
    }
}