/************************ PROJECT ZIXI ************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved.*/
/* This work is licensed under the terms of the MIT license.  */
/**************************************************************/
package com.stuypulse.robot.subsystems.superstructure;

import static org.wpilib.units.Units.*;

import com.stuypulse.robot.constants.FieldConstants;
import com.stuypulse.robot.subsystems.superstructure.hood.Hood;
import com.stuypulse.robot.subsystems.superstructure.shooter.Shooter;
import com.stuypulse.robot.subsystems.superstructure.shooter.ShooterConstants;
import com.stuypulse.robot.subsystems.superstructure.turret.Turret;
import com.stuypulse.robot.subsystems.superstructure.turret.TurretConstants;
import com.stuypulse.robot.subsystems.superstructure.turret.TurretConstants.TurretSettings;
import com.stuypulse.robot.subsystems.swerve.Swerve;
import com.stuypulse.robot.util.PeriodicSubsystem;
import com.stuypulse.robot.util.superstructure.InterpolationCalculator;
import com.stuypulse.robot.util.superstructure.SOTMCalculator;
import com.stuypulse.robot.util.superstructure.TurretAngleCalculator;

import org.wpilib.command3.Command;
import org.wpilib.command3.StateMachine;
import org.wpilib.command3.StateMachine.State;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.filter.Debouncer.DebounceType;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.units.measure.*;

import java.util.function.Supplier;

public class Superstructure extends PeriodicSubsystem {
    private final Turret turret;
    private final Shooter shooter;
    private final Hood hood;
    private final Supplier<Pose2d> swervePoseSupplier;
    private final Supplier<Boolean> driverMovingSupplier;
    private final Supplier<ChassisVelocities> swerveVelocitySupplier;

    private final StateMachine stateMachine;

    private TurretState turretState;
    private final Debouncer readyToShoot;
    private final SOTMCalculator sotmCalculator;
    private final InterpolationCalculator interpolator;

    private ShooterState shooterState;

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
        State idk = stateMachine.addState(Command.noRequirements(coroutine -> {}).named(""));
        stateMachine.setInitialState(idk);

        this.turretState = TurretState.IDLE;
        this.readyToShoot =
                new Debouncer(
                        TurretConstants.TurretSettings.READY_TO_SHOOT_DEBOUNCE.in(Seconds),
                        DebounceType.BOTH);
        this.interpolator = new InterpolationCalculator(this::getTurretPose);
        this.sotmCalculator =
                new SOTMCalculator(
                        interpolator,
                        hood.getHoodAngle(),
                        shooter.getShooterVelocity(),
                        this::getTurretPose,
                        swerve::getPose,
                        swerve::getVelocities);

        this.shooterState = ShooterState.STOP;
    }

    public enum TurretState { // ig
        IDLE("Idle"),
        ZERO("Zero"),
        SCORE("Score"),
        SOTM("SOTM"),
        FOTM("FOTM"),
        FERRY("Ferry"),
        LEFT_CORNER("LeftCorner"),
        RIGHT_CORNER("RightCorner"),
        KB("KitBot"); // kitbot shot up against hub

        private final String name;

        private TurretState(String name) {
            this.name = name;
        }

        @Override
        public String toString() {
            return this.name;
        }
    }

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

    public Command commandTurretState(TurretState state) {
        return run(coroutine -> this.turretState = state)
                .named(getName() + "SetTurret" + state + "State");
    }

    private Angle getTurretAngleToTarget(Pose2d target) {
        return TurretAngleCalculator.getPointAtTargetAngle(
                target.getTranslation(),
                getTurretPose().getTranslation(),
                swervePoseSupplier.get().getRotation().getMeasure());
    }

    public enum ShooterState {
        STOP("Stop"),
        MANUAL_OVERRIDE("ManualOverride"),
        FERRY("Ferry"),
        REVERSE("Reverse"),
        KB("KitBot"),
        LEFT_CORNER("LeftCorner"),
        RIGHT_CORNER("RightCorner"),
        INTERPOLATION("Interpolation"),
        SOTM("SOTM"),
        FOTM("FOTM");

        private final String name;

        private ShooterState(String name) {
            this.name = name;
        }

        @Override
        public String toString() {
            return this.name;
        }
    }

    @Override
    public void periodic() {
        Angle turretTargetAngle =
                switch (turretState) {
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
                turretTargetAngle, driverMovingSupplier.get(), swerveVelocitySupplier.get().omega);

        double error = turret.getTurretAngle().minus(turretTargetAngle).in(Rotations);
        double tolerance =
                switch (turretState) {
                    case SOTM ->
                            getTurretPose()
                                                    .getTranslation()
                                                    .getDistance(
                                                            FieldConstants.HUB_CENTER
                                                                    .getTranslation())
                                            > TurretSettings.SOTM_TOLERANCE_THRESHOLD_METERS.get()
                                    ? TurretSettings.SOTM_TOLERANCE_CLOSE.get() / 360.0
                                    : TurretSettings.SOTM_TOLERANCE_FAR.get() / 360.0;
                    case FOTM -> TurretSettings.FOTM_TOLERANCE.in(Rotations);
                    default -> TurretSettings.TOLERANCE.in(Rotations);
                };
        boolean isReady = readyToShoot.calculate(Math.abs(error) < tolerance);

        // if supposed to be idle or disabled, override the previous instruction with this
        if (turretState.equals(TurretState.IDLE)) {
            turret.runTurretStop();
        }

        AngularVelocity shooterTargetVelocity =
                switch (shooterState) {
                    case STOP -> RPM.zero();
                    case MANUAL_OVERRIDE ->
                            RPM.of(
                                    ShooterConstants.ShooterSettings.Setpoints.MANUAL_OVERRIDE
                                            .get());
                    case FERRY -> interpolator.getInterpolatedFerryRPM();
                    case REVERSE -> ShooterConstants.ShooterSettings.Setpoints.REVERSE;
                    case KB -> ShooterConstants.ShooterSettings.Setpoints.KB;
                    case LEFT_CORNER -> ShooterConstants.ShooterSettings.Setpoints.LEFT_CORNER;
                    case RIGHT_CORNER -> ShooterConstants.ShooterSettings.Setpoints.RIGHT_CORNER;
                    case INTERPOLATION -> interpolator.getInterpolatedShotRPM();
                    case SOTM -> sotmCalculator.calculateShooterRPMSOTM();
                    case FOTM -> sotmCalculator.calculateShooterRPMFOTM();
                };
    }
}
