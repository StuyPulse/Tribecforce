/************************ PROJECT TRIBECBOT *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.subsystems.leds;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Celsius;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Volts;

import com.stuypulse.robot.constants.GlobalSettings;
import com.stuypulse.robot.subsystems.leds.LEDConstants.LEDDeviceConfigs;
import com.stuypulse.robot.subsystems.leds.LEDConstants.LEDSettings;
import com.stuypulse.robot.subsystems.leds.LEDConstants.LEDSimulation;
import com.stuypulse.robot.util.robotsimulation.BatterySimulation;

import org.wpilib.hardware.led.AddressableLED;
import org.wpilib.hardware.led.AddressableLED.ColorOrder;
import org.wpilib.hardware.led.AddressableLEDBuffer;
import org.wpilib.system.RobotController;
import org.wpilib.units.measure.Time;

import com.ctre.phoenix6.configs.CANdleConfiguration;
import com.ctre.phoenix6.signals.RGBWColor;
import com.ctre.phoenix6.sim.CANdleSimState;

import java.util.Arrays;

public class LEDIOSim extends LEDIOReal {
    private final CANdleSimState ledSim;
    private final AddressableLED leds;
    private final AddressableLEDBuffer ledBuffer;
    private final RGBWColor[] rawColors;
    private boolean hasWhiteChannel = false;

    private double simTempC = LEDSimulation.ROOM_TEMPERATURE.in(Celsius);

    private void setColorOrder(CANdleConfiguration config) {
        switch (config.LED.StripType) {
            case RGB -> leds.setColorOrder(ColorOrder.RGB);
            case RGBW -> {
                hasWhiteChannel = true;
                leds.setColorOrder(ColorOrder.RGB);
            }
            case GRB -> leds.setColorOrder(ColorOrder.GRB);
            case GRBW -> {
                hasWhiteChannel = true;
                leds.setColorOrder(ColorOrder.GRB);
            }
            case BRG -> leds.setColorOrder(ColorOrder.BGR);
            case BRGW -> {
                hasWhiteChannel = true;
                leds.setColorOrder(ColorOrder.BGR);
            }
        }
    }

    public LEDIOSim() {
        super();

        this.ledSim = super.leds.getSimState();
        this.leds = new AddressableLED(0);
        this.ledBuffer = new AddressableLEDBuffer(LEDSettings.LED_LENGTH);
        this.rawColors = new RGBWColor[LEDSettings.LED_LENGTH];
        Arrays.fill(rawColors, new RGBWColor(0, 0, 0, 0));

        leds.setLength(LEDSettings.LED_LENGTH);
        setColorOrder(LEDDeviceConfigs.CANDLE_CONFIG);
        leds.setData(ledBuffer);
    }

    private void runSim(Time deltaTime) {
        double ambientTempC = LEDSimulation.ROOM_TEMPERATURE.in(Celsius);

        double totalCurrentAmps = LEDSimulation.IDLE_CURRENT.in(Amps);
        for (RGBWColor color : rawColors) {
            double channelSum =
                    (color.Red + color.Green + color.Blue + (hasWhiteChannel ? color.White : 0))
                            / 255.0;
            totalCurrentAmps += channelSum * LEDSimulation.CURRENT_PER_CHANNEL.in(Amps);
        }

        ledSim.setSupplyVoltage(RobotController.getBatteryVoltage());
        ledSim.setOutputCurrent(totalCurrentAmps);
        BatterySimulation.addCurrentDraw(totalCurrentAmps);

        double fiveVRail =
                LEDSimulation.NOMINAL_FIVE_V_RAIL.in(Volts)
                        - (totalCurrentAmps * LEDSimulation.RAIL_DROOP.in(Volts));
        ledSim.setFiveVRailVoltage(fiveVRail);

        double heatRate =
                Math.pow(totalCurrentAmps, 2) * LEDSimulation.THERMAL_HEATING_COEFF.in(Celsius);
        double coolRate =
                (simTempC - ambientTempC) * LEDSimulation.THERMAL_COOLING_COEFF.in(Celsius);
        simTempC += (heatRate - coolRate) * deltaTime.in(Seconds);
        ledSim.setDeviceTemp(simTempC);
    }

    @Override
    public void updateInputs(LEDIOInputs inputs) {
        runSim(GlobalSettings.DT);
        super.updateInputs(inputs);
    }

    @Override
    public void applyOutputs(LEDIOOutputs outputs) {
        super.applyOutputs(outputs);

        for (LEDPattern pattern : outputs.patterns) {
            RGBWColor color = pattern.color();
            int start = Math.max(0, pattern.start());
            int end = Math.min(LEDSettings.LED_LENGTH - 1, pattern.end());
            int white = hasWhiteChannel ? color.White : 0;

            /**
             * Since AddressableLED doesn't support white channel, white is blended into the RGB
             * channel to try to replicate the color.
             */
            for (int i = start; i <= end; i++) {
                /** Used for electrical simulation calcs. */
                rawColors[i] = new RGBWColor(color.Red, color.Green, color.Blue, white);

                int red = Math.min(255, color.Red + white);
                int green = Math.min(255, color.Green + white);
                int blue = Math.min(255, color.Blue + white);
                ledBuffer.setRGB(i, red, green, blue);
            }
        }
        leds.setData(ledBuffer);
    }
}
