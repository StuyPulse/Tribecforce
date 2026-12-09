/************************ PROJECT TRIBECBOT *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.subsystems.leds;

import com.stuypulse.robot.subsystems.leds.LEDConstants.LEDDeviceConfigs;
import com.stuypulse.robot.subsystems.leds.LEDConstants.LEDDeviceIds;

import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Temperature;
import org.wpilib.units.measure.Voltage;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.controls.SolidColor;
import com.ctre.phoenix6.hardware.CANdle;

import java.util.function.BooleanSupplier;

public class LEDIOReal implements LEDIO {
    protected final CANdle leds;

    private final BooleanSupplier isConnected;
    private final StatusSignal<Voltage> supplyVoltage;
    private final StatusSignal<Voltage> fiveVRailVoltage;
    private final StatusSignal<Current> outputCurrent;
    private final StatusSignal<Temperature> LEDTemperature;
    private final StatusSignal<Boolean> hardwareFault;
    private final StatusSignal<Boolean> underVoltageFault;

    public LEDIOReal() {
        this.leds = new CANdle(LEDDeviceIds.CANDLE_PORT, new CANBus());
        leds.getConfigurator().apply(LEDDeviceConfigs.CANDLE_CONFIG);

        this.isConnected = () -> leds.isConnected();
        this.supplyVoltage = leds.getSupplyVoltage();
        this.fiveVRailVoltage = leds.getFiveVRailVoltage();
        this.outputCurrent = leds.getOutputCurrent();
        this.LEDTemperature = leds.getDeviceTemp();
        this.hardwareFault = leds.getFault_Hardware();
        this.underVoltageFault = leds.getFault_Undervoltage();

        supplyVoltage.setUpdateFrequency(10);
        fiveVRailVoltage.setUpdateFrequency(10);
        outputCurrent.setUpdateFrequency(10);
        LEDTemperature.setUpdateFrequency(10);
        hardwareFault.setUpdateFrequency(4);
        underVoltageFault.setUpdateFrequency(4);
        leds.optimizeBusUtilization();
    }

    @Override
    public void updateInputs(LEDIOInputs inputs) {
        BaseStatusSignal.refreshAll(
                supplyVoltage,
                fiveVRailVoltage,
                outputCurrent,
                LEDTemperature,
                hardwareFault,
                underVoltageFault);

        inputs.isConnected = isConnected.getAsBoolean();
        inputs.supplyVoltage = supplyVoltage.getValue();
        inputs.fiveVRailVoltage = fiveVRailVoltage.getValue();
        inputs.outputCurrent = outputCurrent.getValue();
        inputs.LEDTemperature = LEDTemperature.getValue();
        inputs.hardwareFault = hardwareFault.getValue();
        inputs.underVoltageFault = underVoltageFault.getValue();
    }

    @Override
    public void applyOutputs(LEDIOOutputs outputs) {
        for (LEDPattern pattern : outputs.patterns) {
            SolidColor request =
                    new SolidColor(pattern.start(), pattern.end()).withColor(pattern.color());
            leds.setControl(request);
        }
    }
}
