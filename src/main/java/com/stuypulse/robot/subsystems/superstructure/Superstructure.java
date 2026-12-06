/************************ PROJECT ZIXI ************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved.*/
/* This work is licensed under the terms of the MIT license.  */
/**************************************************************/
package com.stuypulse.robot.subsystems.superstructure;

import com.stuypulse.robot.constants.DriverConstants;
import com.stuypulse.robot.constants.FieldConstants;
import com.stuypulse.robot.constants.GlobalSettings;
import com.stuypulse.robot.subsystems.superstructure.hood.Hood;
import com.stuypulse.robot.subsystems.superstructure.shooter.Shooter;
import com.stuypulse.robot.subsystems.superstructure.turret.Turret;
import com.stuypulse.robot.subsystems.superstructure.turret.TurretConstants;
import com.stuypulse.robot.subsystems.swerve.Swerve;
import com.stuypulse.robot.util.PeriodicSubsystem;
import com.stuypulse.robot.util.superstructure.InterpolationCalculator;
import com.stuypulse.robot.util.superstructure.SOTMCalculator;
import com.stuypulse.robot.util.superstructure.TurretAngleCalculator;

import static org.wpilib.units.Units.Rotations;

import java.util.function.Supplier;

import org.wpilib.command3.Command;
import org.wpilib.command3.StateMachine;
import org.wpilib.command3.StateMachine.State;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.units.measure.Angle;

public class Superstructure extends PeriodicSubsystem {
    private final Turret turret;
    private final Shooter shooter;
    private final Hood hood;
    private final Supplier<Pose2d> swervePoseSupplier;
    private final Supplier<Boolean> driverMovingSupplier;
    private final Supplier<ChassisVelocities> swerveVelocitySupplier;

    private final StateMachine stateMachine;
    private TurretState turretState;

    private final SOTMCalculator sotmCalculator;
    private final InterpolationCalculator interpolator;

    public Superstructure(Turret turret, Shooter shooter, Hood hood, Swerve swerve, Supplier<Boolean> driverMovingSupplier) {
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

        this.interpolator = new InterpolationCalculator(this::getTurretPose);
        this.sotmCalculator = new SOTMCalculator(interpolator, hood.getHoodAngle(), shooter.getShooterRPM(),
                this::getTurretPose, swerve::getPose, swerve::getVelocities);
    }

    private Pose2d getTurretPose() {
        Pose2d robotPose = swervePoseSupplier.get();
        return new Pose2d(
                robotPose.getTranslation()
                        .plus(TurretConstants.TurretSettings.TURRET_OFFSET.getTranslation()
                                .rotateBy(robotPose.getRotation())),
                robotPose.getRotation().plus(new Rotation2d(turret.getTurretAngle())));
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
        return run(coroutine -> this.turretState = state).named(getName() + "SetTurret" + state + "State");
    }

    private Angle getTargetAngle(Pose2d target) {
        return TurretAngleCalculator.getPointAtTargetAngle(target.getTranslation(), getTurretPose().getTranslation(),
                swervePoseSupplier.get().getRotation().getMeasure());
    }

    @Override
    public void periodic() {
        turret.setDriverIsMoving(driverMovingSupplier.get());

        Angle turretTargetAngle = switch (turretState) {
            case ZERO -> Rotations.zero();
            case SCORE -> getTargetAngle(FieldConstants.HUB_CENTER);
            case SOTM -> sotmCalculator.calculateTurretAngleSOTM();
            case FOTM -> sotmCalculator.calculateTurretAngleFOTM();
            case FERRY -> getTargetAngle(FieldConstants.getFerryZonePose(swervePoseSupplier.get()));
            case LEFT_CORNER -> TurretConstants.TurretSettings.LEFT_CORNER;
            case RIGHT_CORNER -> TurretConstants.TurretSettings.RIGHT_CORNER;
            case KB -> TurretConstants.TurretSettings.KB;
            default -> turret.getTurretAngle();
        };
        turret.runTargetPosition(turretTargetAngle, swerveVelocitySupplier.get().omega);

        // if supposed to be idle or disabled, override the previous instruction with this
        if (turretState.equals(TurretState.IDLE)) {
            turret.runTurretStop();
        }
    }
}
