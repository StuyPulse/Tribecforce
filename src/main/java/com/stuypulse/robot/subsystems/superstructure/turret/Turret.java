/************************ PROJECT ZIXI ************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved.*/
/* This work is licensed under the terms of the MIT license.  */
/**************************************************************/
package com.stuypulse.robot.subsystems.superstructure.turret;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Seconds;

import com.stuypulse.robot.constants.GlobalSettings;
import com.stuypulse.robot.subsystems.superstructure.turret.TurretConstants.TurretSettings;
import com.stuypulse.robot.subsystems.superstructure.turret.TurretIO.TurretIOOutputs;
import com.stuypulse.robot.subsystems.superstructure.turret.TurretIO.TurretOutputMode;
import com.stuypulse.robot.util.PeriodicSubsystem;
import com.stuypulse.robot.util.superstructure.TurretAngleCalculator;

import org.wpilib.command3.Command;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.filter.Debouncer.DebounceType;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.units.measure.Angle;
import org.wpilib.util.option.Option;

import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

public class Turret extends PeriodicSubsystem {
    private final TurretIO io;
    private final TurretIOInputsAutoLogged inputs = new TurretIOInputsAutoLogged();
    private final TurretIOOutputs outputs = new TurretIOOutputs();

    @AutoLogOutput(key = "States/Turret")
    private TurretState state;

    private final Debouncer readyToShoot;

    public Turret(TurretIO io) {
        this.io = io;
        this.state = TurretState.SCORE;
        this.readyToShoot =
                new Debouncer(
                        TurretConstants.TurretSettings.READY_TO_SHOOT_DEBOUNCE.in(Seconds),
                        DebounceType.BOTH);
    }

    // STATE
    public enum TurretState {
        IDLE("Idle"),
        ZERO("Zero"),
        SCORE("Score"),
        SOTM("SOTM"),
        FOTM("FOTM"),
        FERRY("Ferry"),
        LEFT_CORNER("LeftCorner"),
        RIGHT_CORNER("RightCorner"),
        KB("KitBot"), // kitbot shot up against hub
        TESTING("Testing");

        private String name;

        private TurretState(String name) {
            this.name = name;
        }

        @Override
        public String toString() {
            return this.name;
        }
    }

    public Command commandTurretState(TurretState state) {
        return run(coroutine -> this.state = state).named(getName() + "Set" + state + "State");
    }

    // EXPOSED INPUT
    public Rotation2d getVectorSpaceAngle() {
        return TurretAngleCalculator.getAbsoluteAngle(
                inputs.encoder17tPosition.in(Degrees), inputs.encoder18tPosition.in(Degrees));
    }

    // OUTPUT MANAGEMENT
    private void runTurretStop() {
        this.outputs.outputMode = TurretOutputMode.STOP;
    }

    private void runTurretPosition(Angle position) {
        this.outputs.targetPosition = position;
    }

    private void runTurretSeedAngle(Rotation2d angle) {
        this.outputs.turretSeedAngle = Option.some(angle); // getVectorSpaceAngle()
    }

    // helper function to get delta degrees between target & current, aware of range
    private double getDelta(double target, double current) {
        double delta = (target - current) % 360;

        if (delta > 180.0) {
            delta -= 360;
        } else if (delta < -180) {
            delta += 360;
        }

        if (current + delta > TurretSettings.RANGE_CW.in(Degrees)) {
            return delta - 360;
        }
        if (current + delta < TurretSettings.RANGE_CCW.in(Degrees)) {
            return delta + 360;
        }

        return delta;
    }

    @Override
    public void periodic() {
        io.readInputs(inputs);
        Logger.processInputs(getName(), inputs);

        if (!GlobalSettings.EnabledSubsystems.TURRET.get()) {
            runTurretStop();
            return;
        }
    }
}
