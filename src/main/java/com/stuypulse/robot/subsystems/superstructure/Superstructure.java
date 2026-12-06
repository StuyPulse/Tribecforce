/************************ PROJECT ZIXI ************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved.*/
/* This work is licensed under the terms of the MIT license.  */
/**************************************************************/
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
import com.stuypulse.robot.subsystems.superstructure.shooter.ShooterConstants.ShooterSettings;
import com.stuypulse.robot.subsystems.superstructure.shooter.Shooter.ShooterState;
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
import org.wpilib.command3.StateMachine;
import org.wpilib.command3.Trigger;
import org.wpilib.command3.StateMachine.State;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.units.measure.*;

import java.util.EnumMap;
import java.util.function.Supplier;

public class Superstructure extends PeriodicSubsystem {
    private final Turret turret;
    private final Shooter shooter;
    private final Hood hood;
    private final Supplier<Pose2d> swervePoseSupplier;
    private final Supplier<Boolean> driverMovingSupplier;
    private final Supplier<ChassisVelocities> swerveVelocitySupplier;

    private final StateMachine stateMachine;
    private SuperstructureState superstructureState;
    private final EnumMap<SuperstructureState, State> machineStates;

    private final SOTMCalculator sotmCalculator;
    private final InterpolationCalculator interpolator;
    private final ConstraintCalculator constraintCalculator;

    public Superstructure(
            Turret turret,
            Shooter shooter,
            Hood hood,
            Swerve swerve,
            Supplier<Boolean> driverMovingSupplier) {
        this.turret = turret;
        this.shooter = shooter;
        this.hood = hood;

        this.swervePoseSupplier = swerve::getPose;
        this.swerveVelocitySupplier = swerve::getVelocities;
        this.driverMovingSupplier = driverMovingSupplier;

        // TODO: add states
        this.stateMachine = new StateMachine("SuperstructureOrchestrator");
        this.superstructureState = SuperstructureState.STOW;
        this.machineStates = new EnumMap<>(SuperstructureState.class);
        for (SuperstructureState superstructureState : SuperstructureState.values()) {
            State stateMachineState = stateMachine.addState(Command.noRequirements(coroutine -> {
                hood.setState(superstructureState.getHoodState());
                shooter.setState(superstructureState.getShooterState());
                turret.setState(superstructureState.getTurretState());
            }).named("SuperstructureSetState" + superstructureState));
            machineStates.put(superstructureState, stateMachineState);
        }
        this.configureStateMachine(swerve);

        this.interpolator = new InterpolationCalculator(this::getTurretPose);
        this.sotmCalculator = new SOTMCalculator(
                interpolator,
                hood.getHoodAngle(),
                shooter.getShooterVelocity(),
                this::getTurretPose,
                swerve::getPose,
                swerve::getVelocities);
        this.constraintCalculator = new ConstraintCalculator(this::getTurretPose, swervePoseSupplier);
    }

    // STATE
    enum SuperstructureState {
        STOW("Stow", HoodState.STOW, ShooterState.INTERPOLATION, TurretState.SCORE),
        MANUAL_OVERRIDE("ManualOverride", HoodState.MANUAL_OVERRIDE, ShooterState.MANUAL_OVERRIDE, TurretState.SCORE),
        FERRY("Ferry", HoodState.FERRY, ShooterState.FERRY, TurretState.FERRY),
        FOTM("FOTM", HoodState.FOTM, ShooterState.FOTM, TurretState.FOTM),
        REVERSE("Reverse", HoodState.MANUAL_OVERRIDE, ShooterState.REVERSE, TurretState.SCORE),
        KB("KitBot", HoodState.KB, ShooterState.KB, TurretState.KB),
        LEFT_CORNER("LeftCorner", HoodState.LEFT_CORNER, ShooterState.LEFT_CORNER, TurretState.LEFT_CORNER),
        RIGHT_CORNER("RightCorner", HoodState.RIGHT_CORNER, ShooterState.RIGHT_CORNER, TurretState.RIGHT_CORNER),
        INTERPOLATION("Interpolation", HoodState.INTERPOLATION, ShooterState.INTERPOLATION, TurretState.SCORE),
        AUTO_INTERPOLATION("AutoInterpolation", HoodState.STOW, ShooterState.INTERPOLATION, TurretState.SCORE),
        AUTO_INTERPOLATION_SOTM("AutoInterpolationSOTM", HoodState.STOW, ShooterState.SOTM, TurretState.SOTM),
        SOTM("SOTM", HoodState.SOTM, ShooterState.SOTM, TurretState.SOTM);

        private final String name;
        private final HoodState hoodState;
        private final ShooterState shooterState;
        private final TurretState turretState;

        private SuperstructureState(String name, HoodState hoodState, ShooterState shooterState,
                TurretState TurretState) {
            this.name = name;
            this.hoodState = hoodState;
            this.shooterState = shooterState;
            this.turretState = TurretState;
        }

        public HoodState getHoodState() {
            return hoodState;
        }

        public ShooterState getShooterState() {
            return shooterState;
        }

        public TurretState getTurretState() {
            return turretState;
        }

        @Override
        public String toString() {
            return this.name;
        }
    }

    private void configureStateMachine(Swerve swerve) {
        this.stateMachine.setInitialState(machineStates.get(SuperstructureState.STOW));
        machineStates.get(SuperstructureState.SOTM)
                .switchTo(machineStates.get(SuperstructureState.STOW))
                .when(() -> constraintCalculator.isOutsideAllianceZone() && Robot.isAutonomous());
    }

    public void setStateWhen(SuperstructureState state, Trigger condition) {
        stateMachine.switchFromAny().to(machineStates.get(state)).when(condition);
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

    private boolean turretReady(Angle target) {
        double tolerance = switch (turret.getState()) {
            case SOTM ->
                getTurretPose()
                        .getTranslation()
                        .getDistance(
                                FieldConstants.HUB_CENTER
                                        .getTranslation()) > TurretSettings.SOTM_TOLERANCE_THRESHOLD_METERS.get()
                                                ? TurretSettings.SOTM_TOLERANCE_CLOSE.get() / 360.0
                                                : TurretSettings.SOTM_TOLERANCE_FAR.get() / 360.0;
            case FOTM -> TurretSettings.FOTM_TOLERANCE.in(Rotations);
            default -> TurretSettings.TOLERANCE.in(Rotations);
        };
        return turret.isReady(tolerance);
    }

    @Override
    public void periodic() {
        // TURRET
        Angle turretTargetAngle = switch (turret.getState()) {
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
        turret.runTargetPosition(turretTargetAngle, driverMovingSupplier.get(), swerveVelocitySupplier.get().omega);
        if (turret.getState().equals(TurretState.IDLE)) {
            turret.runTurretStop();
        }

        // SHOOTER
        AngularVelocity shooterTargetVelocity = switch (shooter.getState()) {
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
        if (shooter.getState().equals(ShooterState.STOP)) {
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
            case INTERPOLATION ->
                hood.runHoodPosition(interpolator.getInterpolatedShotAngle());
            case SOTM -> hood.runHoodPosition(sotmCalculator.calculateHoodAngleSOTM());
            case FOTM -> hood.runHoodPosition(sotmCalculator.calculateHoodAngleFOTM());
            case IDLE -> hood.runHoodStop();
            case HOMING_UPPER -> {
                if (hood.isStalling()) {
                    hood.seedHoodPosition(HoodSettings.MAX_FROM_HORIZON);
                    hood.setState(HoodState.STOW);
                } else {
                    hood.runHoodVoltage(HoodSettings.HOOD_HOMING_VOLTAGE);
                }
            }
            case HOMING_LOWER -> {
                if (hood.isStalling()) {
                    hood.seedHoodPosition(HoodSettings.MIN_FROM_HORIZON);
                    hood.setState(HoodState.STOW);
                } else {
                    hood.runHoodVoltage(HoodSettings.HOOD_HOMING_VOLTAGE.unaryMinus());
                }
            }
        }
        if (!GlobalSettings.EnabledSubsystems.HOOD.get()) {
            hood.runHoodStop();
        }
    }
}
