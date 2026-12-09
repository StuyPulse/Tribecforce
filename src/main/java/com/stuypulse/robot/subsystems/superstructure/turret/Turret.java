/************************ PROJECT TRIBECBOT *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.subsystems.superstructure.turret;

import static org.wpilib.units.Units.*;

import com.stuypulse.robot.constants.GlobalSettings;
import com.stuypulse.robot.subsystems.superstructure.turret.TurretConstants.TurretGains;
import com.stuypulse.robot.subsystems.superstructure.turret.TurretConstants.TurretSettings;
import com.stuypulse.robot.subsystems.superstructure.turret.TurretIO.TurretIOOutputs;
import com.stuypulse.robot.subsystems.superstructure.turret.TurretIO.TurretOutputMode;
import com.stuypulse.robot.util.PeriodicSubsystem;
import com.stuypulse.robot.util.superstructure.TurretAngleCalculator;

import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.filter.Debouncer.DebounceType;
import org.wpilib.units.measure.Angle;

import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

public class Turret extends PeriodicSubsystem {
    private final TurretIO io;
    private final TurretIOInputsAutoLogged inputs = new TurretIOInputsAutoLogged();
    private final TurretIOOutputs outputs = new TurretIOOutputs();

    private boolean hasUsedAbsoluteEncoder;
    private boolean hasInitializedFilter;
    private double prevWrappedTargetAngleDeg;
    private boolean isWrapping;
    private final Debouncer readyToShoot;

    private TurretState state;

    public Turret(TurretIO io) {
        this.io = io;

        this.hasUsedAbsoluteEncoder = false;
        this.hasInitializedFilter = false;
        this.prevWrappedTargetAngleDeg = 0.0; // will get actually initialized in periodic
        this.isWrapping = false;
        this.readyToShoot =
                new Debouncer(
                        TurretConstants.TurretSettings.READY_TO_SHOOT_DEBOUNCE.in(Seconds),
                        DebounceType.BOTH);

        this.state = TurretState.IDLE;
    }

    // STATE

    public enum TurretState { // ig
        IDLE,
        ZERO,
        SCORE,
        SOTM,
        FOTM,
        FERRY,
        LEFT_CORNER,
        RIGHT_CORNER,
        KB; // kitbot shot up against hub
    }

    @AutoLogOutput(key = "Superstructure/Turret/State")
    public TurretState getState() {
        return this.state;
    }

    public void setState(TurretState state) {
        this.state = state;
    }

    // IO GETTERS

    public Angle getTurretAngle() {
        return inputs.turretMotorInputs.position;
    }

    @AutoLogOutput(key = "Superstructure/Turret/Vector Space Angle")
    public Angle getVectorSpaceAngle() {
        return TurretAngleCalculator.getAbsoluteAngle(
                inputs.encoder17tPosition, inputs.encoder18tPosition);
    }

    @AutoLogOutput(key = "Superstructure/Turret/Is Wrapping")
    public boolean isWrapping() {
        return isWrapping;
    }

    public boolean readyToShoot(boolean isFar) {
        double error =
                inputs.turretMotorInputs.position.minus(outputs.targetPosition).in(Rotations);

        double toleranceRotations =
                switch (state) {
                    case SOTM ->
                            isFar
                                    ? TurretSettings.SOTM_TOLERANCE_CLOSE.get() / 360.0
                                    : TurretSettings.SOTM_TOLERANCE_FAR.get() / 360.0;
                    case FOTM -> TurretSettings.FOTM_TOLERANCE.in(Rotations);
                    default -> TurretSettings.TOLERANCE.in(Rotations);
                };
        return readyToShoot.calculate(Math.abs(error) < toleranceRotations);
    }

    // helper function to get delta degrees between target & current, aware of range
    private double getDelta(double targetDegrees, double currentDegrees) {
        double delta = (targetDegrees - currentDegrees) % 360;

        if (delta > 180.0) {
            delta -= 360;
        } else if (delta < -180) {
            delta += 360;
        }

        if (currentDegrees + delta > TurretSettings.RANGE_CW.in(Degrees)) {
            return delta - 360;
        }
        if (currentDegrees + delta < TurretSettings.RANGE_CCW.in(Degrees)) {
            return delta + 360;
        }

        return delta;
    }

    // IO SETTERS

    public void runTurretStop() {
        this.outputs.outputMode = TurretOutputMode.STOP;
    }

    public void runTargetPosition(
            Angle targetPosition,
            boolean driverIsMoving,
            double swerveAngularVelocityRadiansPerSecond) {
        this.outputs.outputMode = TurretOutputMode.POSITION;
        this.outputs.targetPosition = targetPosition;

        double currentAngleDeg = inputs.turretMotorInputs.position.in(Degrees);
        double deltaDeg = getDelta(outputs.targetPosition.in(Degrees), currentAngleDeg);
        double wrappedTargetDeg = currentAngleDeg + deltaDeg;

        if (!hasInitializedFilter) {
            prevWrappedTargetAngleDeg = wrappedTargetDeg;
            hasInitializedFilter = true;
        }

        double delta = wrappedTargetDeg - prevWrappedTargetAngleDeg;

        boolean deltaIsSignificant =
                TurretSettings.SETPOINT_FILTER_THRESHOLD_DEG.lt(Degrees.of(Math.abs(delta)));

        if (deltaIsSignificant || driverIsMoving) {
            prevWrappedTargetAngleDeg = wrappedTargetDeg;
        }

        if (isWrapping) {
            isWrapping = Math.abs(delta) > TurretSettings.GAIN_SWITCHING_THRESHOLD_END.in(Degrees);
        } else {
            isWrapping =
                    Math.abs(delta) > TurretSettings.GAIN_SWITCHING_THRESHOLD_START.in(Degrees);
        }

        double omega = swerveAngularVelocityRadiansPerSecond;
        double omegaFF = TurretGains.kOmega * omega;
        double setpointVelocityRPS = delta / (360 * GlobalSettings.DT.in(Seconds));

        // the component of the turret's setpoint velocity that comes from robot
        // translation
        double translationalComponentVelocityRPS = setpointVelocityRPS - omega / (2 * Math.PI);
        double translationFF = TurretGains.kTranslation * translationalComponentVelocityRPS;

        outputs.feedForward = Volts.of(omegaFF + translationFF);
    }

    // IO

    @Override
    public void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs(getName(), inputs);
        if (!hasUsedAbsoluteEncoder) {
            io.seedTurretAngle(getVectorSpaceAngle());
            hasUsedAbsoluteEncoder = true;
        }
    }

    @Override
    public void periodicAfterScheduler() {
        io.applyOutputs(outputs);
    }
}
