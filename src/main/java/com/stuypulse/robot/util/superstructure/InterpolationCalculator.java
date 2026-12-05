/************************ PROJECT TRIBECBOT *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.util.superstructure;

import java.util.function.Supplier;

import com.stuypulse.robot.constants.FieldConstants;
import com.stuypulse.robot.subsystems.superstructure.SuperstructureSettings.*;
import com.stuypulse.robot.subsystems.superstructure.hood.HoodConstants;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.interpolation.InterpolatingDoubleTreeMap;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.util.option.Option;
import org.wpilib.util.option.Some;

public class InterpolationCalculator {
    private final Supplier<Pose2d> turretPoseSupplier;
    private final InterpolatingDoubleTreeMap distanceAngleInterpolator;
    private final InterpolatingDoubleTreeMap distanceRPMInterpolator;
    private final InterpolatingDoubleTreeMap distanceTOFInterpolator;

    public final InterpolatingDoubleTreeMap ferryingDistanceRPMInterpolator;
    public final InterpolatingDoubleTreeMap ferryingDistanceTOFInterpolator;

    private Option<InterpolatedShotInfo> cachedInterpolatedShotInfo = Option.none();
    private Option<InterpolatedFerryInfo> cachedInterpolatedFerryInfo = Option.none();
    
    public InterpolationCalculator(Supplier<Pose2d> turretPoseSupplier) {
        this.turretPoseSupplier = turretPoseSupplier;

        distanceAngleInterpolator = new InterpolatingDoubleTreeMap();
        for (double[] pair : AngleInterpolation.distanceAngleInterpolationValues) {
            distanceAngleInterpolator.put(pair[0], pair[1]);
        }

        distanceRPMInterpolator = new InterpolatingDoubleTreeMap();
        for (double[] pair : RPMInterpolation.distanceRPMInterpolationValues) {
            distanceRPMInterpolator.put(pair[0], pair[1]);
        }

        distanceTOFInterpolator = new InterpolatingDoubleTreeMap();
        for (double[] pair : TOFInterpolation.distanceTOFInterpolationValues) {
            distanceTOFInterpolator.put(pair[0], pair[1]);
        }

        ferryingDistanceRPMInterpolator = new InterpolatingDoubleTreeMap();
        for(double[] pair: FerryRPMInterpolation.ferryDistanceRPMInterpolation) {
            ferryingDistanceRPMInterpolator.put(pair[0], pair[1]);
        }

        ferryingDistanceTOFInterpolator = new InterpolatingDoubleTreeMap();
        for(double[] pair: FerryTOFInterpolation.FerryTOFInterpolationInterpolation) {
            ferryingDistanceTOFInterpolator.put(pair[0], pair[1]);
        }
    }

    public record InterpolatedShotInfo(
        Rotation2d targetHoodAngle,
        double targetRPM,
        double flightTimeSeconds) {
    }

    public record InterpolatedFerryInfo(
        Rotation2d targetHoodAngle,
        double targetRPM,
        double flightTimeSeconds) {   
    }

    public void clearMemoized() {
        cachedInterpolatedShotInfo = Option.none();
        cachedInterpolatedFerryInfo = Option.none();
    }

    public double getInterpolatedShotRPM() {
        if (cachedInterpolatedShotInfo instanceof Some(InterpolatedShotInfo info)) {
            return info.targetRPM();
        }
        InterpolatedShotInfo info = interpolateShotInfo();
        cachedInterpolatedShotInfo = Option.some(info);
        return info.targetRPM();
    }

    public Rotation2d getInterpolatedShotAngle() {
       if (cachedInterpolatedShotInfo instanceof Some(InterpolatedShotInfo info)) {
            return info.targetHoodAngle();
        }
        InterpolatedShotInfo info = interpolateShotInfo();
        cachedInterpolatedShotInfo = Option.some(info);
        return info.targetHoodAngle();
    }

    public double getInterpolatedFerryRPM() {
        if (cachedInterpolatedFerryInfo instanceof Some(InterpolatedFerryInfo info)) {
            return info.targetRPM();
        }
        InterpolatedFerryInfo info = interpolateFerryingInfo();
        cachedInterpolatedFerryInfo = Option.some(info);
        return info.targetRPM();
    }

    public Rotation2d getInterpolatedFerryAngle() {
        if (cachedInterpolatedFerryInfo instanceof Some(InterpolatedFerryInfo info)) {
            return info.targetHoodAngle();
        }
        InterpolatedFerryInfo info = interpolateFerryingInfo();
        cachedInterpolatedFerryInfo = Option.some(info);
        return info.targetHoodAngle();
    }
    
    public InterpolatedShotInfo interpolateShotInfo(){
        return interpolateShotInfo(turretPoseSupplier.get(), FieldConstants.HUB_CENTER);
    }

    public InterpolatedShotInfo interpolateShotInfo(Pose2d turretPose, Pose2d targetPose) {
        Translation2d hubPose = targetPose.getTranslation();
        Translation2d currentPose = turretPose.getTranslation();

        double distanceMeters = currentPose.getDistance(hubPose);

        Rotation2d targetAngle = Rotation2d.fromRadians(distanceAngleInterpolator.get(distanceMeters));
        double targetRPM = distanceRPMInterpolator.get(distanceMeters);
        double flightTime = distanceTOFInterpolator.get(distanceMeters);

        return new InterpolatedShotInfo(
            targetAngle, 
            targetRPM, 
            flightTime
        );
    }
    
    public InterpolatedFerryInfo interpolateFerryingInfo() {
        Pose2d turretPose = turretPoseSupplier.get();
        Pose2d ferryPose = FieldConstants.getFerryZonePose(turretPose.getTranslation());

        return interpolateFerryingInfo(
            turretPose,
            ferryPose
        );
    }

    public InterpolatedFerryInfo interpolateFerryingInfo(Pose2d turretPose, Pose2d targetPose) {
        Translation2d currentPose = turretPose.getTranslation();
        Translation2d ferryPose = targetPose.getTranslation();

        double distanceMeters = currentPose.getDistance(ferryPose);

        Rotation2d targetAngle = HoodConstants.HoodSettings.Angles.FERRY_ANGLE;
        double targetRPM = ferryingDistanceRPMInterpolator.get(distanceMeters);
        double flightTime = ferryingDistanceTOFInterpolator.get(distanceMeters);
        
        Telemetry.log("Superstructure/Interpolated Ferry Target Angle", targetAngle.getDegrees());
        Telemetry.log("Superstructure/Interpolated Ferry RPM", targetRPM);
        Telemetry.log("Superstructure/Interpolated Ferry TOF", flightTime);

        return new InterpolatedFerryInfo(
            targetAngle, 
            targetRPM, 
            flightTime
        );
    }    
}