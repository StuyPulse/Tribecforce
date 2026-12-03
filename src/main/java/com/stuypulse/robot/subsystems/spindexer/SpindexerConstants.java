package com.stuypulse.robot.subsystems.spindexer;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Seconds;

import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Time;

import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.stuypulse.robot.util.talonfx.config.TalonFXConfig;

public interface SpindexerConstants {
    interface SpindexerSettings {
        double FORWARD_DUTY_CYCLE = 1.0;
        double REVERSE_DUTY_CYCLE = -1.0;

        double STALL_CURRENT_LIMIT = 40.0; // random number as of 3/9

        Current SUPPLY_CURRENT_LIMIT = Amps.of(45);
        Time RAMP_RATE = Seconds.of(0.25);

        double GEAR_RATIO = 11.04 / 1.0;
    }

    interface SpindexerMotorConfig {
        static TalonFXConfig instantiateConfig() {
            return new TalonFXConfig()
                .withInvertedValue(InvertedValue.Clockwise_Positive)
                .withNeutralMode(NeutralModeValue.Brake)

                .withSupplyCurrentLimit(SpindexerSettings.SUPPLY_CURRENT_LIMIT)
                .withStatorCurrentLimitEnabled(false)
                .withRampRate(SpindexerSettings.RAMP_RATE)

                .withPIDConstants(SpindexerGains.kP, SpindexerGains.kI, SpindexerGains.kD, 0)
                .withFFConstants(SpindexerGains.kS, SpindexerGains.kV, SpindexerGains.kA, 0)

                .withSensorToMechanismRatio(SpindexerSettings.GEAR_RATIO);
        }
        TalonFXConfig spindexerLeadConfig = instantiateConfig();
        TalonFXConfig spindexerFollowConfig = instantiateConfig();
    }

    interface SpindexerGains {
        double kP = 1.2;
        double kI = 0.0;
        double kD = 10.0;

        double kS = 0.25;
        double kV = 1.2;
        double kA = 0.010876;
    }
}
