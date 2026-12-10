/************************ PROJECT TRIBECBOT *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.subsystems.leds;

import com.stuypulse.robot.Robot;
import com.stuypulse.robot.constants.GlobalSettings;
import com.stuypulse.robot.subsystems.intake.Intake.PivotState;
import com.stuypulse.robot.subsystems.leds.LEDConstants.LEDSettings;
import com.stuypulse.robot.subsystems.leds.LEDIO.LEDIOOutputs;
import com.stuypulse.robot.subsystems.leds.LEDIO.LEDPattern;
import com.stuypulse.robot.subsystems.superstructure.Superstructure.SuperstructureState;
import com.stuypulse.robot.util.PeriodicSubsystem;

import org.wpilib.command3.Command;
import org.wpilib.util.Color;

import com.ctre.phoenix6.signals.RGBWColor;

import java.util.function.BooleanSupplier;
import java.util.function.IntSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

public class LED extends PeriodicSubsystem {
    private final LEDIO io;
    private final LEDIOInputsAutoLogged inputs;
    private final LEDIOOutputs outputs;

    private final BooleanSupplier isLeftCameraDead;
    private final BooleanSupplier isRightCameraDead;
    private final BooleanSupplier isBackCameraDead;

    private LEDState state;

    public enum LEDState {
        PASSING_TRENCH(LEDSettings.StateColors.PASSING_TRENCH),
        IS_BEHIND_HUB(LEDSettings.StateColors.IS_BEHIND_HUB),
        TURRET_WRAPPING(LEDSettings.StateColors.TURRET_WRAPPING),
        SHOOT_IN_PLACE(LEDSettings.StateColors.SHOOT_IN_PLACE),
        SOTM_ON(LEDSettings.StateColors.SOTM_ON),
        FOTM_ON(LEDSettings.StateColors.FOTM_ON),
        LEFT_CORNER(LEDSettings.StateColors.LEFT_CORNER),
        RIGHT_CORNER(LEDSettings.StateColors.RIGHT_CORNER),
        KB_DISTANCE(LEDSettings.StateColors.KB_DISTANCE),
        STOP_ROLLERS(LEDSettings.StateColors.STOP_ROLLERS),
        ROLLERS_REVERSE(LEDSettings.StateColors.ROLLERS_REVERSE),
        RESET_HEADING(LEDSettings.StateColors.RESET_HEADING),
        X_WHEELS(LEDSettings.StateColors.X_WHEELS),
        INTAKE_STOW(LEDSettings.StateColors.INTAKE_STOW),
        INTAKE_DEPLOYED(LEDSettings.StateColors.INTAKE_DEPLOYED),
        DISABLED_ALIGNED(LEDSettings.StateColors.DISABLED_ALIGNED),
        DISABLED(LEDSettings.StateColors.DISABLED),
        AUTON_COLOR_ONE(LEDSettings.StateColors.AUTON_ONE),
        AUTON_COLOR_TWO(LEDSettings.StateColors.AUTON_TWO);

        private final RGBWColor color;

        LEDState(RGBWColor color) {
            this.color = color;
        }

        public RGBWColor getColor() {
            return color;
        }
    }

    public LED(
            LEDIO io,
            BooleanSupplier isLeftCameraDead,
            BooleanSupplier isRightCameraDead,
            BooleanSupplier isBackCameraDead) {
        this.io = io;
        this.inputs = new LEDIOInputsAutoLogged();
        this.outputs = new LEDIOOutputs();

        this.isLeftCameraDead = isLeftCameraDead;
        this.isRightCameraDead = isRightCameraDead;
        this.isBackCameraDead = isBackCameraDead;

        setState(LEDState.DISABLED);
    }

    private void setState(LEDState state) {
        this.state = state;
    }

    @AutoLogOutput(key = "LED/State")
    public LEDState getState() {
        return state;
    }

    @Override
    public void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs("LED", inputs);
    }

    @Override
    public void periodicAfterScheduler() {
        if (!GlobalSettings.EnabledSubsystems.LED.get()) {
            setState(LEDState.DISABLED);
        }

        outputs.patterns.clear();
        outputs.patterns.add(
                new LEDPattern(LEDSettings.STRIP_START, LEDSettings.LED_LENGTH, state.getColor()));

        // add limelight dead strips
        if (isLeftCameraDead.getAsBoolean()) {
            outputs.patterns.add(
                    new LEDPattern(
                            LEDSettings.LEFT_DEAD_START,
                            LEDSettings.LEFT_DEAD_END,
                            LEDSettings.StateColors.LLDEAD));
        }
        if (isRightCameraDead.getAsBoolean()) {
            outputs.patterns.add(
                    new LEDPattern(
                            LEDSettings.RIGHT_DEAD_START,
                            LEDSettings.RIGHT_DEAD_END,
                            LEDSettings.StateColors.LLDEAD));
        }
        if (isBackCameraDead.getAsBoolean()) {
            outputs.patterns.add(
                    new LEDPattern(
                            LEDSettings.BACK_DEAD_START,
                            LEDSettings.BACK_DEAD_END,
                            LEDSettings.StateColors.LLDEAD));
        }

        io.applyOutputs(outputs);

        for (LEDPattern pattern : outputs.patterns) {
            RGBWColor color = pattern.color();
            Logger.recordOutput(
                    "LED/Pattern/" + pattern.start() + "-" + pattern.end(),
                    new Color(color.Red, color.Green, color.Blue));
        }
    }

    public Command commandState(LEDState state) {
        return run(c -> setState(state)).named("Set" + getName() + " state to " + state);
    }

    /** TODO: add superstructure/turret state suppliers when they are implemented */
    public Command defaultCommand(
            BooleanSupplier isUnderTrench,
            BooleanSupplier isTurretWrapping,
            Supplier<SuperstructureState> superstructureState,
            IntSupplier maxTagCount,
            Supplier<PivotState> intakePivotState) {
        return runRepeatedly(
                        () -> {
                            if (Robot.isDisabled()) {
                                if (maxTagCount.getAsInt()
                                        >= LEDSettings.DESIRED_TAGS_WHEN_DISABLED) {
                                    setState(LEDState.DISABLED_ALIGNED);
                                } else {
                                    setState(LEDState.DISABLED);
                                }
                                return;
                            }

                            if (isUnderTrench.getAsBoolean()) {
                                setState(LEDState.PASSING_TRENCH);
                            } else if (isTurretWrapping.getAsBoolean()) {
                                setState(LEDState.TURRET_WRAPPING);
                            } else if (superstructureState.get()
                                    == SuperstructureState.LEFT_CORNER) {
                                setState(LEDState.LEFT_CORNER);
                            } else if (superstructureState.get()
                                    == SuperstructureState.RIGHT_CORNER) {
                                setState(LEDState.RIGHT_CORNER);
                            } else if (superstructureState.get() == SuperstructureState.KB) {
                                setState(LEDState.KB_DISTANCE);
                            } else if (superstructureState.get() == SuperstructureState.SOTM) {
                                setState(LEDState.SOTM_ON);
                            } else if (superstructureState.get() == SuperstructureState.FOTM) {
                                setState(LEDState.FOTM_ON);
                            }
                            // else if (superstructure.getState() == SuperstructureState.STOW) {
                            //     leds.changeState(LedState.RESET);
                            // }
                            else if (intakePivotState.get() == PivotState.STOW) {
                                setState(LEDState.INTAKE_STOW);
                            } else if (intakePivotState.get() == PivotState.DEPLOY) {
                                setState(LEDState.INTAKE_DEPLOYED);
                            }
                        })
                .withPriority(Command.LOWEST_PRIORITY)
                .named("LED Default Command");
    }
}
