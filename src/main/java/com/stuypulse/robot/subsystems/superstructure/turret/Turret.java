/************************ PROJECT ZIXI ************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved.*/
/* This work is licensed under the terms of the MIT license.  */
/**************************************************************/
package com.stuypulse.robot.subsystems.superstructure.turret;

import static org.wpilib.units.Units.*;

import com.stuypulse.robot.constants.FieldConstants;
import com.stuypulse.robot.constants.GlobalSettings;
import com.stuypulse.robot.subsystems.superstructure.Superstructure.TurretState;
import com.stuypulse.robot.subsystems.superstructure.turret.TurretConstants.TurretGains;
import com.stuypulse.robot.subsystems.superstructure.turret.TurretConstants.TurretSettings;
import com.stuypulse.robot.subsystems.superstructure.turret.TurretIO.TurretIOOutputs;
import com.stuypulse.robot.subsystems.superstructure.turret.TurretIO.TurretOutputMode;
import com.stuypulse.robot.util.PeriodicSubsystem;
import com.stuypulse.robot.util.superstructure.TurretAngleCalculator;

import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.filter.Debouncer.DebounceType;
import org.wpilib.math.geometry.Pose2d;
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

    private boolean hasUsedAbsoluteEncoder;
    private boolean hasInitializedFilter;
    private double prevWrappedTargetAngleDeg;
    private boolean driverIsMoving;
    private boolean isWrapping;

    public Turret(TurretIO io) {
        this.io = io;
        this.state = TurretState.SCORE;
        this.readyToShoot =
                new Debouncer(
                        TurretConstants.TurretSettings.READY_TO_SHOOT_DEBOUNCE.in(Seconds),
                        DebounceType.BOTH);

        this.hasUsedAbsoluteEncoder = false;
        this.hasInitializedFilter = false;
        this.prevWrappedTargetAngleDeg = 0.0; // will get actually initialized in periodic
        this.driverIsMoving = false;
        this.isWrapping = false;
    }

    // STATE - handled by superstructure

    // EXPOSED INPUT
    public Angle getVectorSpaceAngle() {
        return TurretAngleCalculator.getAbsoluteAngle(
                inputs.encoder17tPosition, inputs.encoder18tPosition);
    }

    public Angle getTurretAngle() {
        return inputs.turretMotorInputs.position;
    }

    // OUTPUT MANAGEMENT - HELPERS

    private void seedTurretAngle(Angle angle) {
        this.outputs.turretSeedAngle = Option.some(angle); // getVectorSpaceAngle()
    }

    public boolean turretReadyToShoot(Pose2d turretPose) {
        double error = inputs.turretMotorInputs.position.minus(outputs.targetPosition).in(Rotations);

        double tolerance = switch (state) {
            case SOTM -> 
                turretPose.getTranslation().getDistance(FieldConstants.HUB_CENTER.getTranslation()) > 
                TurretSettings.SOTM_TOLERANCE_THRESHOLD_METERS.get() ?
                TurretSettings.SOTM_TOLERANCE_CLOSE.get() / 360.0 :
                TurretSettings.SOTM_TOLERANCE_FAR.get() / 360.0;
            case FOTM -> TurretSettings.FOTM_TOLERANCE.in(Rotations);
            default  -> TurretSettings.TOLERANCE.in(Rotations);
        };

        return readyToShoot.calculate(Math.abs(error) < tolerance);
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

    // SUPERSTRUCTURE-EXPOSED MANAGEMENT METHODS
    public void runTurretStop() {
        this.outputs.outputMode = TurretOutputMode.STOP;
    }

    public void runTargetPosition(Angle targetPosition, double swerveAngularVelocityRadiansPerSecond) {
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

        boolean deltaIsSignificant = TurretSettings.SETPOINT_FILTER_THRESHOLD_DEG.lt(Degrees.of(Math.abs(delta)));

        if (deltaIsSignificant || driverIsMoving) {
            prevWrappedTargetAngleDeg = wrappedTargetDeg;
        }

        if(isWrapping) {
            isWrapping = Math.abs(delta) > TurretSettings.GAIN_SWITCHING_THRESHOLD_END.in(Degrees);
        } else {
            isWrapping = Math.abs(delta) > TurretSettings.GAIN_SWITCHING_THRESHOLD_START.in(Degrees);
        }

        double omega = swerveAngularVelocityRadiansPerSecond;
        double omegaFF = TurretGains.kOmega * omega;
        double setpointVelocityRPS = delta / (360 * GlobalSettings.DT.in(Seconds));

        // the component of the turret's setpoint velocity that comes from robot translation
        double translationalComponentVelocityRPS = setpointVelocityRPS - omega / (2 * Math.PI);
        double translationFF = TurretGains.kTranslation * translationalComponentVelocityRPS;

        outputs.feedForward = Volts.of(omegaFF + translationFF);
    }

    public void setDriverIsMoving(boolean isMoving) {
        this.driverIsMoving = isMoving;
    }

    @Override
    public void periodic() {
        io.readInputs(inputs);
        Logger.processInputs(getName(), inputs);
        if (!hasUsedAbsoluteEncoder) {
            seedTurretAngle(getVectorSpaceAngle());
        }
    }
}
