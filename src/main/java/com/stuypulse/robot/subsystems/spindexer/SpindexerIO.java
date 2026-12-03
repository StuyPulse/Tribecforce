package com.stuypulse.robot.subsystems.spindexer;

import org.littletonrobotics.junction.AutoLog;

public interface SpindexerIO {
    @AutoLog
    class SpindexerIOInputs {

    }

    class SpindexerIOOutputs {

    }

    public default void updateInputs(SpindexerIOInputs inputs) {}
    public default void applyOutputs(SpindexerIOOutputs outputs) {}
}
