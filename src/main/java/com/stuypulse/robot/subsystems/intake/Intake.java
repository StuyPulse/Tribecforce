/************************ PROJECT TRIBECBOT *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.subsystems.intake;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Seconds;

import com.stuypulse.robot.constants.GlobalSettings;
import com.stuypulse.robot.subsystems.intake.IntakeConstants.IntakeSettings;
import com.stuypulse.robot.subsystems.intake.IntakeIO.IntakeIOOutputs;
import com.stuypulse.robot.subsystems.intake.IntakeIO.PivotIOOutputMode;
import com.stuypulse.robot.subsystems.intake.IntakeIO.RollerIOOutputMode;
import com.stuypulse.robot.util.AsymmetricDebouncer;
import com.stuypulse.robot.util.PeriodicSubsystem;

import org.wpilib.command3.Command;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.filter.Debouncer.DebounceType;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Voltage;

import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

public class Intake extends PeriodicSubsystem {
    private final IntakeIO io;
    private final IntakeIOInputsAutoLogged inputs;
    private final IntakeIOOutputs outputs;

    private final AsymmetricDebouncer pivotPositionDebouncer;
    private final Debouncer pivotStallingDebouncer;

    @AutoLogOutput private PivotState pivotState;
    @AutoLogOutput private RollerState rollerState;

    public enum PivotState {
        DEPLOY,
        STOW,
        DIGEST,
        HOME
    }

    public enum RollerState {
        FORWARD,
        REVERSE,
        STOP
    }

    public Intake(IntakeIO io) {
        this.io = io;
        inputs = new IntakeIOInputsAutoLogged();
        outputs = new IntakeIOOutputs();

        pivotPositionDebouncer =
                new AsymmetricDebouncer(
                        IntakeSettings.PIVOT_POSITION_DEBOUNCE_RISE,
                        IntakeSettings.PIVOT_POSITION_DEBOUNCE_FALL);
        pivotStallingDebouncer =
                new Debouncer(IntakeSettings.PIVOT_STALL_DEBOUNCE.in(Seconds), DebounceType.BOTH);

        pivotState = PivotState.STOW;
        rollerState = RollerState.STOP;
    }

    public PivotState getPivotState() {
        return pivotState;
    }

    public RollerState getRollerState() {
        return rollerState;
    }

    private void runPivotPosition(Angle position) {
        outputs.pivotMode = PivotIOOutputMode.POSITION;
        outputs.pivotTargetPosition = position;
    }

    private void runPivotVoltage(Voltage voltage) {
        outputs.pivotMode = PivotIOOutputMode.VOLTAGE;
        outputs.pivotTargetVoltage = voltage;
    }

    private void runPivotTorqueCurrent(Current current) {
        outputs.pivotMode = PivotIOOutputMode.TORQUE_CURRENT;
        outputs.pivotTargetCurrent = current;
    }

    private void runRollersDutyCycle(double output) {
        outputs.rollerMode = RollerIOOutputMode.DUTY_CYCLE;
        outputs.rollerTargetDutyCycle = output;
    }

    private void stopRollers() {
        outputs.rollerMode = RollerIOOutputMode.STOP;
    }

    private void stopPivot() {
        outputs.pivotMode = PivotIOOutputMode.STOP;
    }

    @AutoLogOutput(key = "Intake/Pivot Below Threshold")
    private boolean pivotBelowThreshold() {
        return pivotPositionDebouncer.calculate(
                inputs.pivotInputs.position.gt(IntakeSettings.ANGLE_THRESHOLD_FOR_HOLDING_VOLTAGE));
    }

    @AutoLogOutput(key = "Intake/Can Run Rollers")
    private boolean canRunRollers() {
        return inputs.pivotInputs.position.lte(IntakeSettings.ROLLER_START_THRESHOLD);
    }

    @AutoLogOutput(key = "Intake/Pivot Stalling")
    private boolean pivotStalling() {
        return pivotStallingDebouncer.calculate(
                inputs.pivotInputs.statorCurrent.abs(Amps)
                        > IntakeSettings.PIVOT_STALL_CURRENT.in(Amps));
    }

    @Override
    public void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs("Intake", inputs);

        if (!GlobalSettings.EnabledSubsystems.INTAKE.get()) {
            stopPivot();
            stopRollers();
            return;
        }

        switch (pivotState) {
            case DEPLOY -> {
                if (pivotBelowThreshold()) {
                    runPivotTorqueCurrent(IntakeSettings.PUSHDOWN_CURRENT);
                } else {
                    runPivotPosition(IntakeSettings.PIVOT_DEPLOY_ANGLE);
                }
            }

            case STOW -> runPivotPosition(IntakeSettings.PIVOT_STOW_ANGLE);

            case DIGEST -> runPivotPosition(IntakeSettings.PIVOT_DIGEST_ANGLE);

            case HOME -> {
                runPivotVoltage(IntakeSettings.HOMING_VOLTAGE);
                if (pivotStalling()) io.seedPivot(IntakeSettings.PIVOT_DEPLOY_ANGLE);
            }
        }

        if (canRunRollers()) {
            switch (rollerState) {
                case FORWARD -> runRollersDutyCycle(1);
                case REVERSE -> runRollersDutyCycle(-1);
                case STOP -> stopRollers();
            }
        } else {
            stopRollers();
        }
    }

    @Override
    public void periodicAfterScheduler() {
        io.applyOutputs(outputs);
    }

    private Command setStates(PivotState pivot, RollerState rollers, String name) {
        return run(coroutine -> {
                    pivotState = pivot;
                    rollerState = rollers;
                })
                .named(name);
    }

    public Command deploy() {
        return setStates(PivotState.DEPLOY, RollerState.FORWARD, "Intake Deploy");
    }

    public Command stow() {
        return setStates(PivotState.STOW, RollerState.STOP, "Intake Stop");
    }

    public Command home() {
        return setStates(PivotState.HOME, RollerState.STOP, "Intake Home");
    }

    public Command outtake() {
        return setStates(PivotState.DEPLOY, RollerState.REVERSE, "Intake Outtake");
    }

    public Command stopRollersDeployed() {
        return setStates(PivotState.DEPLOY, RollerState.STOP, "Intake Stop Rollers Deployed");
    }

    public Command stopRollersSamePivot() {
        return setStates(pivotState, RollerState.STOP, "Intake Stop Rollers");
    }

    public Command digest() {
        return run(coroutine -> {
                    rollerState = RollerState.STOP;
                    for (int i = 0; i < 3; i++) {
                        pivotState = PivotState.DIGEST;
                        coroutine.wait(Seconds.of(0.5));
                        pivotState = PivotState.DEPLOY;
                        coroutine.wait(Seconds.of(0.5));
                    }
                })
                .named("Intake Digest");
    }

    public Command seedDeployed() {
        return Command.noRequirements(
                        coroutine -> {
                            io.seedPivot(IntakeSettings.PIVOT_DEPLOY_ANGLE);
                            this.pivotState = PivotState.DEPLOY;
                        })
                .named("IntakeZeroDeployed");
    }

    public Command seedStowed() {
        return Command.noRequirements(
                        coroutine -> {
                            io.seedPivot(IntakeSettings.PIVOT_STOW_ANGLE);
                            this.pivotState = PivotState.STOW;
                        })
                .named("IntakeSeedStowed");
    }
}
