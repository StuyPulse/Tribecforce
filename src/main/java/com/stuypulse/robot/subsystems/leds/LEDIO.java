package com.stuypulse.robot.subsystems.leds;

import java.util.ArrayList;
import java.util.List;

import org.littletonrobotics.junction.AutoLog;

import com.ctre.phoenix6.signals.RGBWColor;

public interface LEDIO {
    @AutoLog
    class LEDIOInputs {

    }

    class LEDIOOutputs {
        public final List<LEDPattern> patterns = new ArrayList<>();
    }

    record LEDPattern(int start, int end, RGBWColor color) {}

    public default void updateInputs(LEDIOInputs inputs) {}
    public default void applyOutputs(LEDIOOutputs outputs) {}
}
