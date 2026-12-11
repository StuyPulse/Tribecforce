/************************ PROJECT TRIBECBOT *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.subsystems.superstructure;

import static org.wpilib.units.Units.*;

import com.stuypulse.robot.Robot;
import com.stuypulse.robot.constants.FieldConstants;
import com.stuypulse.robot.constants.GlobalSettings;
import com.stuypulse.robot.subsystems.superstructure.hood.Hood;
import com.stuypulse.robot.subsystems.superstructure.hood.Hood.HoodState;
import com.stuypulse.robot.subsystems.superstructure.hood.HoodConstants.HoodSettings;
import com.stuypulse.robot.subsystems.superstructure.hood.HoodConstants.HoodSettings.Angles;
import com.stuypulse.robot.subsystems.superstructure.shooter.Shooter;
import com.stuypulse.robot.subsystems.superstructure.shooter.Shooter.ShooterState;
import com.stuypulse.robot.subsystems.superstructure.shooter.ShooterConstants.ShooterSettings;
import com.stuypulse.robot.subsystems.superstructure.turret.Turret;
import com.stuypulse.robot.subsystems.superstructure.turret.Turret.TurretState;
import com.stuypulse.robot.subsystems.superstructure.turret.TurretConstants;
import com.stuypulse.robot.subsystems.superstructure.turret.TurretConstants.TurretSettings;
import com.stuypulse.robot.subsystems.swerve.Swerve;
import com.stuypulse.robot.util.PeriodicSubsystem;
import com.stuypulse.robot.util.superstructure.ConstraintCalculator;
import com.stuypulse.robot.util.superstructure.InterpolationCalculator;
import com.stuypulse.robot.util.superstructure.SOTMCalculator;
import com.stuypulse.robot.util.superstructure.TurretAngleCalculator;

import org.wpilib.command3.Command;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.units.measure.*;

import java.util.function.BooleanSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.AutoLogOutput;

public class Superstructure extends PeriodicSubsystem {
    private final Hood hood;
    private final Shooter shooter;
    private final Turret turret;
    private final Supplier<Pose2d> swervePoseSupplier;
    private final BooleanSupplier driverMovingSupplier;
    private final Supplier<ChassisVelocities> swerveVelocitySupplier;

    private SuperstructureState superstructureState;

    private final SOTMCalculator sotmCalculator;
    private final InterpolationCalculator interpolator;
    private final ConstraintCalculator constraintCalculator;

    public Superstructure(
            Hood hood,
            Shooter shooter,
            Turret turret,
            Swerve swerve,
            BooleanSupplier driverMovingSupplier) {
        this.hood = hood;
        this.shooter = shooter;
        this.turret = turret;

        this.swervePoseSupplier = swerve::getPose;
        this.swerveVelocitySupplier = swerve::getVelocities;
        this.driverMovingSupplier = driverMovingSupplier;

        this.superstructureState = SuperstructureState.STOW;

        this.interpolator = new InterpolationCalculator(this::getTurretPose);
        this.sotmCalculator =
                new SOTMCalculator(
                        interpolator,
                        hood.getHoodAngle(),
                        shooter.getShooterVelocity(),
                        this::getTurretPose,
                        swerve::getPose,
                        swerve::getVelocities);
        this.constraintCalculator =
                new ConstraintCalculator(this::getTurretPose, swervePoseSupplier);
    }

    // STATE
    public enum SuperstructureState {
        STOW(HoodState.STOW, ShooterState.INTERPOLATION, TurretState.SCORE),
        MANUAL_OVERRIDE(HoodState.MANUAL_OVERRIDE, ShooterState.MANUAL_OVERRIDE, TurretState.SCORE),
        FERRY(HoodState.FERRY, ShooterState.FERRY, TurretState.FERRY),
        FOTM(HoodState.FOTM, ShooterState.FOTM, TurretState.FOTM),
        REVERSE(HoodState.MANUAL_OVERRIDE, ShooterState.REVERSE, TurretState.SCORE),
        KB(HoodState.KB, ShooterState.KB, TurretState.KB),
        LEFT_CORNER(HoodState.LEFT_CORNER, ShooterState.LEFT_CORNER, TurretState.LEFT_CORNER),
        RIGHT_CORNER(HoodState.RIGHT_CORNER, ShooterState.RIGHT_CORNER, TurretState.RIGHT_CORNER),
        INTERPOLATION(HoodState.INTERPOLATION, ShooterState.INTERPOLATION, TurretState.SCORE),
        AUTO_INTERPOLATION(HoodState.STOW, ShooterState.INTERPOLATION, TurretState.SCORE),
        AUTO_INTERPOLATION_SOTM(HoodState.STOW, ShooterState.SOTM, TurretState.SOTM),
        SOTM(HoodState.SOTM, ShooterState.SOTM, TurretState.SOTM);

        private final HoodState hoodState;
        private final ShooterState shooterState;
        private final TurretState turretState;

        private SuperstructureState(
                HoodState hoodState, ShooterState shooterState, TurretState TurretState) {
            this.hoodState = hoodState;
            this.shooterState = shooterState;
            this.turretState = TurretState;
        }

        public HoodState getHoodState() {
            return this.hoodState;
        }

        public TurretState getTurretState() {
            return this.turretState;
        }

        public ShooterState getShooterState() {
            return this.shooterState;
        }
    }

    @AutoLogOutput(key = "Superstructure/State")
    public SuperstructureState getState() {
        return this.superstructureState;
    }

    private void setState(SuperstructureState state) {
        this.superstructureState = state;
        hood.setState(state.getHoodState());
        shooter.setState(state.getShooterState());
        turret.setState(state.getTurretState());
    }

    public Command commandSuperstructureState(SuperstructureState state) {
        return run(coroutine -> {
                    setState(state);
                })
                .named("Set " + getName() + " state to " + state);
    }

    // TURRET
    private Pose2d getTurretPose() {
        Pose2d robotPose = swervePoseSupplier.get();
        return new Pose2d(
                robotPose
                        .getTranslation()
                        .plus(
                                TurretConstants.TurretSettings.TURRET_OFFSET
                                        .getTranslation()
                                        .rotateBy(robotPose.getRotation())),
                robotPose.getRotation().plus(new Rotation2d(turret.getTurretAngle())));
    }

    private Angle getTurretAngleToTarget(Pose2d target) {
        return TurretAngleCalculator.getPointAtTargetAngle(
                target.getTranslation(),
                getTurretPose().getTranslation(),
                swervePoseSupplier.get().getRotation().getMeasure());
    }

    @AutoLogOutput(key = "Superstructure/Turret/Ready To Shoot")
    private boolean turretReadyToShoot() {
        return turret.readyToShoot(
                getTurretPose()
                                .getTranslation()
                                .getDistance(FieldConstants.HUB_CENTER.getTranslation())
                        > TurretSettings.SOTM_TOLERANCE_THRESHOLD_METERS.get());
    }

    public Command seedHoodAtUpperHardStop() {
        return Command.noRequirements(
                        c -> {
                            hood.seedHoodAtUpperHardStop();
                        })
                .named("set hood at upper hard stop");
    }

    public Command seedHoodAtLowerHardStop() {
        return Command.noRequirements(
                        c -> {
                            hood.seedHoodAtLowerHardStop();
                        })
                .named("set hood at lower hard stop");
    }

    public boolean isTurretWrapping() {
        return turret.isWrapping();
    }

    public boolean isUnderTrench() {
        return constraintCalculator.isUnderTrench();
    }

    public boolean isInOpponentZone() {
        return constraintCalculator.isInOpponentZone();
    }

    public boolean isBehindTower() {
        return constraintCalculator.isBehindTower();
    }

    public boolean isBehindHub() {
        return constraintCalculator.isBehindHub();
    }

    public boolean isOutsideAllianceZone() {
        return constraintCalculator.isOutsideAllianceZone();
    }

    public boolean shouldStop() {
        return superstructureState == SuperstructureState.SOTM
                && constraintCalculator.isOutsideAllianceZone()
                && !Robot.isAutonomous();
    }

    @AutoLogOutput
    public boolean readyToShoot() {
        return turretReadyToShoot() && hood.readyToShoot() && shooter.readyToShoot();
    }

    @Override
    public void periodic() {
        // finally has a purpose
        interpolator.clearMemoized();
        constraintCalculator.clearMemoized();
    }

    @Override
    public void periodicAfterScheduler() {
        if (superstructureState == SuperstructureState.SOTM) {
            sotmCalculator.updateSOTMSolution();
        } else if (superstructureState == SuperstructureState.FOTM) {
            sotmCalculator.updateFOTMSolution();
        }
        // TURRET
        Angle turretTargetAngle =
                switch (turret.getState()) {
                    case ZERO -> Rotations.zero();
                    case SCORE -> getTurretAngleToTarget(FieldConstants.HUB_CENTER);
                    case SOTM -> sotmCalculator.calculateTurretAngleSOTM();
                    case FOTM -> sotmCalculator.calculateTurretAngleFOTM();
                    case FERRY ->
                            getTurretAngleToTarget(
                                    FieldConstants.getFerryZonePose(swervePoseSupplier.get()));
                    case LEFT_CORNER -> TurretConstants.TurretSettings.LEFT_CORNER;
                    case RIGHT_CORNER -> TurretConstants.TurretSettings.RIGHT_CORNER;
                    case KB -> TurretConstants.TurretSettings.KB;
                    default -> turret.getTurretAngle();
                };
        turret.runTargetPosition(
                turretTargetAngle,
                driverMovingSupplier.getAsBoolean(),
                swerveVelocitySupplier.get().omega);
        if (turret.getState() == TurretState.IDLE
                || !GlobalSettings.EnabledSubsystems.TURRET.getAsBoolean()) {
            turret.runTurretStop();
        }

        // SHOOTER
        AngularVelocity shooterTargetVelocity =
                switch (shooter.getState()) {
                    case MANUAL_OVERRIDE -> RPM.of(ShooterSettings.Setpoints.MANUAL_OVERRIDE.get());
                    case FERRY -> interpolator.getInterpolatedFerryRPM();
                    case REVERSE -> ShooterSettings.Setpoints.REVERSE;
                    case KB -> ShooterSettings.Setpoints.KB;
                    case LEFT_CORNER -> ShooterSettings.Setpoints.LEFT_CORNER;
                    case RIGHT_CORNER -> ShooterSettings.Setpoints.RIGHT_CORNER;
                    case INTERPOLATION -> interpolator.getInterpolatedShotRPM();
                    case SOTM -> sotmCalculator.calculateShooterRPMSOTM();
                    case FOTM -> sotmCalculator.calculateShooterRPMFOTM();
                    default -> RPM.zero();
                };
        shooter.runTargetVelocity(shooterTargetVelocity);
        if (shooter.getState() == ShooterState.STOP
                || !GlobalSettings.EnabledSubsystems.SHOOTER.getAsBoolean()) {
            shooter.runShooterStop();
        }

        // HOOD
        switch (hood.getState()) {
            case STOW -> hood.runHoodPosition(Angles.STOW);
            case FERRY -> hood.runHoodPosition(interpolator.getInterpolatedFerryAngle());
            case MANUAL_OVERRIDE -> hood.runHoodPosition(Degrees.of(Angles.MANUAL_OVERRIDE.get()));
            case KB -> hood.runHoodPosition(Angles.KB);
            case LEFT_CORNER -> hood.runHoodPosition(Angles.LEFT_CORNER);
            case RIGHT_CORNER -> hood.runHoodPosition(Angles.RIGHT_CORNER);
            case INTERPOLATION -> hood.runHoodPosition(interpolator.getInterpolatedShotAngle());
            case SOTM -> hood.runHoodPosition(sotmCalculator.calculateHoodAngleSOTM());
            case FOTM -> hood.runHoodPosition(sotmCalculator.calculateHoodAngleFOTM());
            case IDLE -> hood.runHoodStop();
            case HOMING_UPPER -> {
                if (hood.isStalling()) {
                    hood.seedHoodAtUpperHardStop();
                    hood.setState(HoodState.STOW);
                } else {
                    hood.runHoodVoltage(HoodSettings.HOOD_HOMING_VOLTAGE);
                }
            }
            case HOMING_LOWER -> {
                if (hood.isStalling()) {
                    hood.seedHoodAtLowerHardStop();
                    hood.setState(HoodState.STOW);
                } else {
                    hood.runHoodVoltage(HoodSettings.HOOD_HOMING_VOLTAGE.unaryMinus());
                }
            }
        }
        if (hood.getState() == HoodState.IDLE
                || !GlobalSettings.EnabledSubsystems.HOOD.getAsBoolean()) {
            hood.runHoodStop();
        }
    }
}
