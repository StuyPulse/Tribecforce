/************************ PROJECT TRIBECBOT *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.subsystems.leds;

import static org.wpilib.units.Units.Celsius;
import static org.wpilib.units.Units.Feet;
import static org.wpilib.units.Units.Milliamps;
import static org.wpilib.units.Units.Millivolts;
import static org.wpilib.units.Units.Volts;

import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Temperature;
import org.wpilib.units.measure.Voltage;
import org.wpilib.util.Color;

import com.ctre.phoenix6.configs.CANdleConfiguration;
import com.ctre.phoenix6.configs.CANdleFeaturesConfigs;
import com.ctre.phoenix6.configs.LEDConfigs;
import com.ctre.phoenix6.controls.SolidColor;
import com.ctre.phoenix6.signals.LossOfSignalBehaviorValue;
import com.ctre.phoenix6.signals.RGBWColor;
import com.ctre.phoenix6.signals.StatusLedWhenActiveValue;
import com.ctre.phoenix6.signals.StripTypeValue;

public interface LEDConstants {
    interface LEDSettings {
        int STRIP_START = 8; // CANdle already
        int LED_LENGTH = STRIP_START + 21; // has 8 LEDs

        SolidColor solidColorRequest =
                new SolidColor(0, LED_LENGTH - 1).withColor(new RGBWColor(Color.RED));

        static RGBWColor rgbwConverter(Color color) {
            return new RGBWColor(color);
        }

        interface StateColors {
            RGBWColor PASSING_TRENCH = rgbwConverter(Color.RED);
            RGBWColor IS_BEHIND_HUB = rgbwConverter(Color.RED);

            // RGBWColor CLIMB_ALIGNING = rgbwConverter(Color.kYellow);
            // RGBWColor CLIMB_ALIGNED = rgbwConverter(Color.kGreen);
            // RGBWColor CLIMBING = rgbwConverter(Color.kRed);

            RGBWColor TURRET_WRAPPING = rgbwConverter(Color.RED);
            // RGBWColor LEFT_WARNING = rgbwConverter(Color.kBlack); // TBD
            // RGBWColor RIGHT_WARNING = rgbwConverter(Color.kBlack); // TBD

            RGBWColor SHOOT_IN_PLACE = rgbwConverter(Color.PURPLE);

            RGBWColor SOTM_ON = rgbwConverter(Color.GREEN);
            RGBWColor FOTM_ON = rgbwConverter(Color.DARK_BLUE);
            RGBWColor LEFT_CORNER = rgbwConverter(Color.PURPLE);
            RGBWColor RIGHT_CORNER = rgbwConverter(Color.BLUE);

            RGBWColor KB_DISTANCE = rgbwConverter(Color.PINK);

            RGBWColor STOP_ROLLERS = rgbwConverter(Color.YELLOW);
            RGBWColor ROLLERS_REVERSE = rgbwConverter(Color.YELLOW_GREEN);

            RGBWColor RESET_HEADING = rgbwConverter(Color.YELLOW);
            RGBWColor X_WHEELS = rgbwConverter(Color.RED);

            RGBWColor INTAKE_STOW = rgbwConverter(Color.BROWN); // broken
            RGBWColor INTAKE_DEPLOYED = rgbwConverter(Color.PURPLE); // broken

            RGBWColor DISABLED_ALIGNED = rgbwConverter(Color.GREEN);
            RGBWColor DISABLED = rgbwConverter(Color.RED);

            RGBWColor AUTON_ONE = rgbwConverter(Color.BLUE);
            RGBWColor AUTON_TWO = rgbwConverter(Color.ORANGE);

            RGBWColor LLDEAD = rgbwConverter(Color.WHITE);

            // SolidColor RIGHT_DEAD_STRIP =
            // new SolidColor(LEDConstants.LED_LENGTH - 6, LEDConstants.LED_LENGTH - 2);
            // SolidColor BACK_DEAD_STRIP =
            // new SolidColor(LEDConstants.LED_LENGTH - 13, LEDConstants.LED_LENGTH - 9);
            // SolidColor LEFT_DEAD_STRIP =
            // new SolidColor(LEDConstants.LED_LENGTH - 20, LEDConstants.LED_LENGTH - 16);
            // SolidColor CANDLE_DEAD_STRIP = new SolidColor(0, 7);

            // RGBWColor.gradient(GradientType.kDiscontinuous, Color.kRed,
            // Color.kWhite).scrollAtRelativeSpeed(Percent.per(Second).of(25));
        }

        int RIGHT_DEAD_START = LED_LENGTH - 6;
        int RIGHT_DEAD_END = LED_LENGTH - 2;

        int BACK_DEAD_START = LED_LENGTH - 13;
        int BACK_DEAD_END = LED_LENGTH - 9;

        int LEFT_DEAD_START = LED_LENGTH - 20;
        int LEFT_DEAD_END = LED_LENGTH - 16;

        int CANDLE_START = 0;
        int CANDLE_END = 7;

        int DESIRED_TAGS_WHEN_DISABLED = 2;

        Distance APRIL_TAG_DISTANCE_THRESHOLD = Feet.of(2);
    }

    interface LEDSimulation {
        /** ~20mA per RGBW channel at 255 */
        Current CURRENT_PER_CHANNEL = Milliamps.of(20);

        /** ~20mA idle current draw */
        Current IDLE_CURRENT = Milliamps.of(20);

        Temperature ROOM_TEMPERATURE = Celsius.of(22.0);

        Voltage NOMINAL_FIVE_V_RAIL = Volts.of(5.05);

        /**
         * Rail droop in volts per amp. Used to calculate voltage drop based on the total current.
         */
        Voltage RAIL_DROOP = Millivolts.of(40);

        /**
         * Thermal heating coefficient in degrees Celsius per amp squared. Used to calculate
         * temperature rise based on the total current.
         */
        Temperature THERMAL_HEATING_COEFF = Celsius.of(0.15);

        /**
         * Thermal cooling coefficient in degrees Celsius per amp squared. Used to calculate
         * temperature drop based on the total current.
         */
        Temperature THERMAL_COOLING_COEFF = Celsius.of(0.05);
    }

    interface LEDDeviceConfigs {
        CANdleConfiguration CANDLE_CONFIG =
                new CANdleConfiguration()
                        .withLED(
                                new LEDConfigs()
                                        .withBrightnessScalar(1.0)
                                        .withStripType(StripTypeValue.GRB)
                                        .withLossOfSignalBehavior(
                                                LossOfSignalBehaviorValue.KeepRunning))
                        .withCANdleFeatures(
                                new CANdleFeaturesConfigs()
                                        .withStatusLedWhenActive(StatusLedWhenActiveValue.Enabled));
    }

    interface LEDDeviceIds {
        int LED_PORT = 1;
        int CANDLE_PORT = 61;
    }
}
