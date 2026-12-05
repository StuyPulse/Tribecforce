package com.stuypulse.robot.subsystems.leds;

import java.util.ArrayList;
import java.util.List;

import org.littletonrobotics.junction.AutoLog;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Temperature;
import org.wpilib.units.measure.Voltage;

import static org.wpilib.units.Units.Volts;
import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Celsius;

import com.ctre.phoenix6.signals.RGBWColor;

public interface LEDIO {
    @AutoLog
    class LEDIOInputs {
        public boolean isConnected = false;
        public Voltage supplyVoltage = Volts.zero();
        public Voltage fiveVRailVoltage = Volts.zero();
        public Current outputCurrentAmps = Amps.zero();
        public Temperature LEDTemperature = Celsius.zero();
        public boolean hardwareFault = false;
        public boolean underVoltageFault = false;
    }

    class LEDIOOutputs {
        public final List<LEDPattern> patterns = new ArrayList<>();
    }

    record LEDPattern(int start, int end, RGBWColor color) {}

    public default void updateInputs(LEDIOInputs inputs) {}
    public default void applyOutputs(LEDIOOutputs outputs) {}
}
