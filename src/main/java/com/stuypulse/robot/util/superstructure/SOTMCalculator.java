/************************ PROJECT TRIBECBOT *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.util.superstructure;

import com.stuypulse.robot.Robot;
import com.stuypulse.robot.constants.FieldConstants;
import com.stuypulse.robot.subsystems.superstructure.SuperstructureSettings;
import com.stuypulse.robot.subsystems.superstructure.hood.HoodConstants.HoodSettings;
import com.stuypulse.robot.util.superstructure.InterpolationCalculator.InterpolatedFerryInfo;
import com.stuypulse.robot.util.superstructure.InterpolationCalculator.InterpolatedShotInfo;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Twist2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.smartdashboard.FieldObject2d;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;

import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;

public class SOTMCalculator {
    // private final LoggedNetworkBoolean accountForAccel = new LoggedNetworkBoolean(
    //         "Superstructure/SOTM/account for accel", false);

    // private final LinearAcceleration g = MetersPerSecondPerSecond.of(9.81);

    private final InterpolationCalculator interpolator;

    private final Supplier<Pose2d> turretPoseSupplier;
    private final Supplier<Pose2d> swervePoseSupplier;
    private final Supplier<ChassisVelocities> swerveVelocitiesSupplier;

    private MoveSolution hubSol;
    private MoveSolution ferrySol;

    private FieldObject2d hubPose2d;
    private FieldObject2d virtualHubPose2d;
    private FieldObject2d futureTurretPose2d;

    private FieldObject2d ferryPose2d;
    private FieldObject2d virtualFerryPose2d;

    public record MoveSolution(
            Angle targetHoodAngle,
            Angle targetTurretAngle,
            AngularVelocity targetShooterRPM,
            Pose2d virtualPose,
            double flightTime) {}

    public SOTMCalculator(
            InterpolationCalculator interpolator,
            Angle hoodAngle,
            AngularVelocity shooterRPM,
            Supplier<Pose2d> turretPoseSupplier,
            Supplier<Pose2d> swervePoseSupplier,
            Supplier<ChassisVelocities> swerveVelocitiesSupplier) {
        this.interpolator = interpolator;
        this.turretPoseSupplier = turretPoseSupplier;
        this.swervePoseSupplier = swervePoseSupplier;
        this.swerveVelocitiesSupplier = swerveVelocitiesSupplier;

        hubSol =
                new MoveSolution(
                        hoodAngle,
                        turretPoseSupplier.get().getRotation().getMeasure(),
                        shooterRPM,
                        FieldConstants.HUB_CENTER,
                        0.0);

        ferrySol =
                new MoveSolution(
                        hoodAngle,
                        turretPoseSupplier.get().getRotation().getMeasure(),
                        shooterRPM,
                        FieldConstants.getFerryZonePose(swervePoseSupplier.get()),
                        0.0);

        hubPose2d = FieldConstants.FIELD_2D.getObject("hubPose");
        virtualHubPose2d = FieldConstants.FIELD_2D.getObject("virtualHubPose");

        ferryPose2d = FieldConstants.FIELD_2D.getObject("ferryPose");
        virtualFerryPose2d = FieldConstants.FIELD_2D.getObject("virtualFerryPose");

        futureTurretPose2d = FieldConstants.FIELD_2D.getObject("futureTurretPose");
    }

    private MoveSolution solveSOTM(
            Pose2d turretPose,
            Pose2d targetPose,
            Angle robotHeading,
            double vTurretX,
            double vTurretY,
            int maxIterations,
            double timeTolerance) {

        /*
         * Start with v_ball * flightTime = distanceToTargetPose.
         *
         * We know that v_ball = v_robot + v_shooter, so
         * (v_robot + v_shooter) * flightTime = distanceToTargetPose
         *
         * Rearranging, we can get
         * (v_shooter) * flight_time = distanceToTargetPose - v_robot * flightTime
         *
         * So we can instead shoot at a virtual pose and treat the robot as stationary:
         * distanceToVirtualPose = distanceToTargetPose - v_robot * flightTime
         * (v_shooter) * flight_time = distanceToVirtualPose
         *
         * Looking at the first equation, we can find the virtual pose with the flight
         * time,
         * but looking at the second equation, to get the flight time we need to
         * solveBallisticWithSpeed()
         * using the virtual pose, so we have a circular dependence.
         *
         * Thus, we can make an initial guess for the flight time: the flight time if
         * the robot were stationary
         * We want our guess to converge such that the left side equals the right side:
         * (v_shooter) * t_guess = distanceToVirtualPose = distance - v_robot * t_guess,
         * which would make t_guess = flightTime
         *
         * We do the right side first using our inital guess, and then update t_guess
         * with a new guess by
         * calculating the flightTime to that virtualPose.
         *
         * The pose is that the flightTime converges within maxIterations.
         */

        InterpolatedShotInfo sol = interpolator.interpolateShotInfo(turretPose, targetPose);
        InterpolatedShotInfo newSol;

        double t_guess = sol.flightTimeSeconds();

        Pose2d virtualPose = targetPose;

        for (int i = 0; i < maxIterations; i++) {

            // SmartDashboard.putNumber("Superstructure/SOTM/iteration #", i);

            double dx = vTurretX * t_guess;
            double dy = vTurretY * t_guess;

            virtualPose =
                    new Pose2d(
                            targetPose.getX() - dx,
                            targetPose.getY() - dy,
                            targetPose.getRotation());

            newSol = interpolator.interpolateShotInfo(turretPose, virtualPose);

            if (Math.abs(newSol.flightTimeSeconds() - t_guess) < timeTolerance) {
                break;
            }

            t_guess = newSol.flightTimeSeconds();

            sol = newSol;
        }

        Translation2d virtualTranslation = virtualPose.getTranslation();
        Translation2d turretTranslation = turretPose.getTranslation();

        // double yaw = Math.atan2(
        // virtualTranslation.getY() - turretTranslation.getY(),
        // virtualTranslation.getX() - turretTranslation.getX()
        // );

        // Rotation2d targetTurretAngle = Robot.isReal() ?
        // Rotation2d.fromRadians(-yaw).plus(robotPose.getRotation()) :
        // Rotation2d.fromRadians(yaw).minus(robotPose.getRotation());

        return new MoveSolution(
                sol.targetHoodAngle(),
                TurretAngleCalculator.getPointAtTargetAngle(
                        virtualTranslation, turretTranslation, robotHeading),
                sol.targetRPM(),
                virtualPose,
                sol.flightTimeSeconds());
    }

    private MoveSolution solveFOTM(
            Pose2d turretPose,
            Pose2d targetPose,
            Angle robotHeading,
            double vTurretX,
            double vTurretY,
            int maxIterations,
            double timeTolerance) {

        InterpolatedFerryInfo sol = interpolator.interpolateFerryingInfo(turretPose, targetPose);

        double t_guess = sol.flightTimeSeconds();

        Pose2d virtualPose = targetPose;

        for (int i = 0; i < maxIterations; i++) {

            // SmartDashboard.putNumber("Superstructure/FOTM/iteration #", i);

            double dx = vTurretX * t_guess;
            double dy = vTurretY * t_guess;

            virtualPose =
                    new Pose2d(
                            targetPose.getX() - dx,
                            targetPose.getY() - dy,
                            targetPose.getRotation());

            InterpolatedFerryInfo newSol =
                    interpolator.interpolateFerryingInfo(turretPose, virtualPose);

            if (Math.abs(newSol.flightTimeSeconds() - t_guess) < timeTolerance) {
                break;
            }

            t_guess = newSol.flightTimeSeconds();

            sol = newSol;
        }

        if (virtualPose.getY() >= FieldConstants.FIELD_LAYOUT.getFieldWidth()) {
            virtualPose =
                    new Pose2d(
                            virtualPose.getX(),
                            FieldConstants.FIELD_LAYOUT.getFieldWidth(),
                            virtualPose.getRotation());
        } else if (virtualPose.getY() <= 0) {
            virtualPose = new Pose2d(virtualPose.getX(), 0, virtualPose.getRotation());
        }

        Translation2d virtualTranslation = virtualPose.getTranslation();
        Translation2d turretTranslation = turretPose.getTranslation();

        return new MoveSolution(
                sol.targetHoodAngle(),
                TurretAngleCalculator.getPointAtTargetAngle(
                        virtualTranslation, turretTranslation, robotHeading),
                sol.targetRPM(),
                virtualPose,
                sol.flightTimeSeconds());
    }

    public void updateSOTMSolution() {
        Pose2d robotPose = swervePoseSupplier.get();
        Pose2d turretPose = turretPoseSupplier.get();
        ChassisVelocities robotRelativeSpeeds = swerveVelocitiesSupplier.get();

        ChassisVelocities fieldRelativeSpeeds =
                robotRelativeSpeeds.toFieldRelative(robotPose.getRotation());

        // Pigeon2 pigeon = swerve.getPigeon2();
        // double ax = pigeon.getAccelerationX().getValueAsDouble() * g;
        // double ay = pigeon.getAccelerationY().getValueAsDouble() * g;

        Transform2d robotToTurret = turretPose.minus(robotPose);
        double omega = robotRelativeSpeeds.omega;

        /*
         * There is a delay dt between the target turret angle and the actual turret
         * angle. That is, by the time the
         * turret reaches its target angle, the robot would already be at a future
         * position and rotation.
         * To account for this, we simply use the robot's pose and rotation dt time in
         * the future instead of the current robot pose and rotation
         * to calculate the turret angle, shooter rpm, and hood angle.
         * That way, when we reach tolerance and fire at the future pose and rotation,
         * the parameters will be correct.
         */

        double t = SuperstructureSettings.SOTM.UPDATE_DELAY.getAsDouble();

        Pose2d futureRobotPose =
                robotPose.plus(
                        new Twist2d(
                                        robotRelativeSpeeds.vx * t,
                                        robotRelativeSpeeds.vy * t,
                                        omega * t)
                                .exp());

        // if (accountForAccel.get()) {
        // futureRobotPose = robotPose.exp(
        // new Twist2d (
        // robotRelativeSpeeds.vxMetersPerSecond * t + 0.5 * ax * t*t,
        // robotRelativeSpeeds.vyMetersPerSecond * t + 0.5 * ay * t*t,
        // omega * t
        // )
        // );
        // }

        Pose2d futureTurretPose = futureRobotPose.transformBy(robotToTurret);

        Translation2d r = turretPose.getTranslation().minus(robotPose.getTranslation());
        // not only does the ball exit with the xy velocity of the turret, but also the
        // tangential velocity from the robot's rotation (r * omega)
        double vTurretX = fieldRelativeSpeeds.vx - omega * r.getY();
        double vTurretY = fieldRelativeSpeeds.vy + omega * r.getX();

        // if (accountForAccel.get()) {
        // Translation2d fieldAccel = new Translation2d(ax, ay)
        // .rotateBy(robotPose.getRotation());

        // vTurretX += fieldAccel.getX() * t;
        // vTurretY += fieldAccel.getY() * t;
        // }

        /*
         * this part simply shifts where we're aiming from the hub's center to the
         * corresponding rim of the hub
         * based on our field relative robot velocity.
         * i.e. if we are moving up torwards the hub, we shift our aim down to the
         * bottom rim of the hub.
         */

        // Vector2D oppositeDirection = new Vector2D(new Translation2d(
        // -fieldRelativeSpeeds.vxMetersPerSecond,
        // -fieldRelativeSpeeds.vyMetersPerSecond
        // ));

        // if (oppositeDirection.magnitude() <
        // Settings.Swerve.MODULE_VELOCITY_DEADBAND_M_PER_S) {
        // oppositeDirection = Vector2D.kOrigin;
        // }
        // else {
        // oppositeDirection = oppositeDirection.normalize();
        // }

        // hubPose = hubPose.plus(
        // new Transform2d(
        // oppositeDirection.x * Field.HUB_RADIUS,
        // oppositeDirection.y * Field.HUB_RADIUS,
        // Rotation2d.kZero
        // )
        // );

        hubSol =
                solveSOTM(
                        futureTurretPose,
                        FieldConstants.HUB_CENTER,
                        futureRobotPose.getRotation().getMeasure(),
                        vTurretX,
                        vTurretY,
                        SuperstructureSettings.SOTM.MAX_ITERATIONS,
                        SuperstructureSettings.SOTM.TIME_TOLERANCE);

        hubPose2d.setPose(
                Robot.isBlue()
                        ? FieldConstants.HUB_CENTER
                        : FieldConstants.transformToOppositeAlliance(FieldConstants.HUB_CENTER));
        virtualHubPose2d.setPose(
                (Robot.isBlue()
                        ? hubSol.virtualPose()
                        : FieldConstants.transformToOppositeAlliance(hubSol.virtualPose())));
        futureTurretPose2d.setPose(
                (Robot.isBlue()
                        ? futureTurretPose
                        : FieldConstants.transformToOppositeAlliance(futureTurretPose)));

        // SmartDashboard.putNumber("Superstructure/SOTM/calculated turret angle",
        // hubSol.targetTurretAngle().getDegrees());
        // SmartDashboard.putNumber("Superstructure/SOTM/calculated hood angle",
        // hubSol.targetHoodAngle().getDegrees());
        // SmartDashboard.putNumber("Superstructure/SOTM/calculated flight time",
        // hubSol.flightTime());

        Logger.recordOutput("Superstructure/SOTM/virtual pose", virtualHubPose2d.getPose());
        Logger.recordOutput(
                "Superstructure/SOTM/turret dist to virtual pose",
                futureTurretPose
                        .getTranslation()
                        .getDistance(hubSol.virtualPose().getTranslation()));
    }

    public void updateFOTMSolution() {
        Pose2d turretPose = turretPoseSupplier.get();
        Pose2d robotPose = swervePoseSupplier.get();
        Pose2d ferryPose = FieldConstants.getFerryZonePose(turretPose);

        ChassisVelocities robotRelativeSpeeds = swerveVelocitiesSupplier.get();
        ChassisVelocities fieldRelativeSpeeds =
                robotRelativeSpeeds.toFieldRelative(robotPose.getRotation());

        double omega = robotRelativeSpeeds.omega;
        double t = SuperstructureSettings.SOTM.UPDATE_DELAY.getAsDouble();

        Pose2d futureRobotPose =
                robotPose.plus(
                        new Twist2d(
                                        robotRelativeSpeeds.vx * t,
                                        robotRelativeSpeeds.vy * t,
                                        omega * t)
                                .exp());

        Transform2d robotToTurret = turretPose.minus(robotPose);
        Pose2d futureTurretPose = futureRobotPose.transformBy(robotToTurret);

        Translation2d r = turretPose.getTranslation().minus(robotPose.getTranslation());

        double vTurretX = fieldRelativeSpeeds.vx - omega * r.getY();
        double vTurretY = fieldRelativeSpeeds.vy + omega * r.getX();

        ferrySol =
                solveFOTM(
                        futureTurretPose,
                        ferryPose,
                        futureRobotPose.getRotation().getMeasure(),
                        vTurretX,
                        vTurretY,
                        SuperstructureSettings.SOTM.MAX_ITERATIONS,
                        SuperstructureSettings.SOTM.TIME_TOLERANCE);

        ferryPose2d.setPose(
                Robot.isBlue() ? ferryPose : FieldConstants.transformToOppositeAlliance(ferryPose));
        virtualFerryPose2d.setPose(
                (Robot.isBlue()
                        ? ferrySol.virtualPose()
                        : FieldConstants.transformToOppositeAlliance(ferrySol.virtualPose())));
        futureTurretPose2d.setPose(
                (Robot.isBlue()
                        ? futureTurretPose
                        : FieldConstants.transformToOppositeAlliance(futureTurretPose)));

        // SmartDashboard.putNumber("Superstructure/FOTM/calculated turret angle",
        // ferrySol.targetTurretAngle().getDegrees());
        // SmartDashboard.putNumber("Superstructure/FOTM/calculated hood angle",
        // ferrySol.targetHoodAngle().getDegrees());
        // SmartDashboard.putNumber("Superstructure/FOTM/calculated flight time",
        // ferrySol.flightTime());
        // SmartDashboard.putNumber("Superstructure/FOTM/turret dist to ferry pose",
        // futureTurretPose.getTranslation().getDistance(ferrySol.virtualPose().getTranslation()));
    }

    public Angle calculateHoodAngleSOTM() {
        return hubSol.targetHoodAngle();
    }

    public Angle calculateTurretAngleSOTM() {
        return hubSol.targetTurretAngle();
    }

    public AngularVelocity calculateShooterRPMSOTM() {
        return hubSol.targetShooterRPM();
    }

    public Angle calculateHoodAngleFOTM() {
        // TODO: don't forget to change this back to the solution!!
        // return ferrySol.targetHoodAngle();
        // return Rotation2d.fromDegrees(40);
        return HoodSettings.Angles.FERRY_ANGLE;
    }

    public Angle calculateTurretAngleFOTM() {
        return ferrySol.targetTurretAngle();
    }

    public AngularVelocity calculateShooterRPMFOTM() {
        return ferrySol.targetShooterRPM();
    }
}
