/************************ PROJECT TRIBECBOT *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.util.superstructure;

import static org.wpilib.units.Units.Meters;

import com.stuypulse.robot.constants.FieldConstants;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.util.option.Option;
import org.wpilib.util.option.Some;

import java.util.function.Supplier;

public class ConstraintCalculator {
    private final Supplier<Pose2d> turretPoseSupplier;
    private final Supplier<Pose2d> swervePoseSupplier;

    public ConstraintCalculator(
            Supplier<Pose2d> turretPoseSupplier, Supplier<Pose2d> swervePoseSupplier) {
        this.turretPoseSupplier = turretPoseSupplier;
        this.swervePoseSupplier = swervePoseSupplier;
    }

    // SUPERSTRUCTURE
    // TODO: might wanna change some of these initialized values like isBehindTower indicates that
    // we are in the alliance zone
    private Option<Boolean> isBehindHub = Option.none();
    private Option<Boolean> isOutsideAllianceZone = Option.none();
    private Option<Boolean> isInOpponentZone = Option.none();
    private Option<Boolean> isUnderTrench = Option.none();
    private Option<Boolean> isBehindTower = Option.none();
    private Option<Boolean> isBtwnOppHubAndWall = Option.none();

    public boolean isUnderTrench() {
        if (this.isUnderTrench instanceof Some(Boolean underTrench)) {
            return underTrench;
        }
        Translation2d turretTranslation = turretPoseSupplier.get().getTranslation();

        boolean isBetweenRightTrenchesY =
                FieldConstants.AllianceRightTrench.rightEdge.getY() < turretTranslation.getY()
                        && FieldConstants.AllianceRightTrench.leftEdge.getY()
                                > turretTranslation.getY();

        boolean isBetweenLeftTrenchesY =
                FieldConstants.AllianceLeftTrench.rightEdge.getY() < turretTranslation.getY()
                        && FieldConstants.AllianceLeftTrench.leftEdge.getY()
                                > turretTranslation.getY();

        boolean isUnderAllianceTrenchX =
                Math.abs(
                                turretTranslation.getX()
                                        - FieldConstants.AllianceRightTrench.rightEdge.getX())
                        < FieldConstants.TRENCH_HOOD_TOLERANCE.in(Meters);

        boolean isUnderOpponentTrenchX =
                Math.abs(
                                turretTranslation.getX()
                                        - FieldConstants.OpponentRightTrench.rightEdge.getX())
                        < FieldConstants.TRENCH_HOOD_TOLERANCE.in(Meters);

        boolean underTrench =
                (isBetweenRightTrenchesY || isBetweenLeftTrenchesY)
                        && (isUnderAllianceTrenchX || isUnderOpponentTrenchX);

        this.isUnderTrench = Option.some(underTrench);
        return underTrench;
    }

    public boolean isInOpponentZone() {
        if (this.isInOpponentZone instanceof Some(Boolean inOpponentZone)) {
            return inOpponentZone;
        }
        Translation2d turretTranslation = turretPoseSupplier.get().getTranslation();
        boolean inOpponentZone =
                turretTranslation.getX() > FieldConstants.OPPONENT_ZONE_X.in(Meters);
        this.isInOpponentZone = Option.some(inOpponentZone);
        return inOpponentZone;
    }

    public boolean isBehindTower() {
        if (isBehindTower instanceof Some(Boolean behindTower)) {
            return behindTower;
        }

        boolean withinTowerX =
                swervePoseSupplier.get().getTranslation().getX()
                        < FieldConstants.TOWER_FAR_CENTER.getX();
        Translation2d turretTranslation = turretPoseSupplier.get().getTranslation();
        boolean withinTowerY =
                FieldConstants.TOWER_FAR_RIGHT.getY() < turretTranslation.getY()
                        && turretTranslation.getY() < FieldConstants.TOWER_FAR_LEFT.getY();
        boolean behindTower = withinTowerX && withinTowerY;
        isBehindTower = Option.some(behindTower);

        return behindTower;
    }

    /**
     * Checks whether the robot turret pose is behind the hub or not in the neutral zone. For
     * stopping ferrying to prevent fuel hitting the hub.
     *
     * @return true if robot turret pose is behind the hub.
     */
    public boolean isBehindHub() {
        if (isBehindHub instanceof Some(Boolean behindHub)) {
            return behindHub;
        }
        // === TRIANGLE === (CUSTOM VERTEX)
        Translation2d turretTranslation = turretPoseSupplier.get().getTranslation();

        boolean behindHubX = FieldConstants.HUB_FAR_LEFT_CORNER.getX() < turretTranslation.getX();

        Pose2d hubFarLeftCornerWithTolerance =
                new Pose2d(
                        FieldConstants.HUB_FAR_LEFT_CORNER.getMeasureX(),
                        FieldConstants.HUB_FAR_LEFT_CORNER
                                .getMeasureY()
                                .plus(FieldConstants.BEHIND_HUB_TOLERANCE_Y),
                        Rotation2d.ZERO);
        Pose2d hubFarRightCornerWithTolerance =
                new Pose2d(
                        FieldConstants.HUB_FAR_RIGHT_CORNER.getMeasureX(),
                        FieldConstants.HUB_FAR_RIGHT_CORNER
                                .getMeasureY()
                                .minus(FieldConstants.BEHIND_HUB_TOLERANCE_Y),
                        Rotation2d.ZERO);

        double leftY =
                ((hubFarLeftCornerWithTolerance.getY()
                                                - FieldConstants.BEHIND_HUB_TRIANGLE_VERTEX.getY())
                                        / (hubFarLeftCornerWithTolerance.getX()
                                                - FieldConstants.BEHIND_HUB_TRIANGLE_VERTEX
                                                        .getX())) // (Slope)
                                * (turretTranslation.getX() - hubFarLeftCornerWithTolerance.getX())
                        + hubFarLeftCornerWithTolerance
                                .getY(); // *(robotX - hubCornerX) + (hubCornerY)
        double rightY =
                ((hubFarRightCornerWithTolerance.getY()
                                                - FieldConstants.BEHIND_HUB_TRIANGLE_VERTEX.getY())
                                        / (hubFarRightCornerWithTolerance.getX()
                                                - FieldConstants.BEHIND_HUB_TRIANGLE_VERTEX
                                                        .getX())) // (Slope)
                                * (turretTranslation.getX() - hubFarRightCornerWithTolerance.getX())
                        + hubFarRightCornerWithTolerance
                                .getY(); // *(robotX - hubCornerX) + (hubCornerY)

        boolean withinHubY = rightY < turretTranslation.getY() && turretTranslation.getY() < leftY;

        boolean behindHub = behindHubX && withinHubY;
        isBehindHub = Option.some(behindHubX && withinHubY);
        return behindHub;
    }

    public boolean isOutsideAllianceZone() {
        if (isOutsideAllianceZone instanceof Some(Boolean outsideAllianceZone)) {
            return outsideAllianceZone;
        }
        boolean outsideAllianceZone =
                swervePoseSupplier.get().getX()
                        > FieldConstants.AllianceRightTrench.rightEdge.getX()
                                + FieldConstants.TRENCH_HOOD_TOLERANCE.in(Meters);
        isOutsideAllianceZone = Option.some(outsideAllianceZone);

        return outsideAllianceZone;
    }

    public boolean isBtwnOppHubAndWall() {
        if (isBtwnOppHubAndWall instanceof Some(Boolean between)) {
            return between;
        }

        Translation2d turretTranslation = turretPoseSupplier.get().getTranslation();

        boolean btwnOppHubAndWallX =
                turretTranslation.getX() < FieldConstants.FIELD_LAYOUT.getFieldLength()
                        && turretTranslation.getX() > FieldConstants.OPPONENT_HUB_DS_X.in(Meters);
        boolean btwnOppHubAndWallY =
                turretTranslation.getY() < FieldConstants.HUB_FAR_LEFT_CORNER.getY()
                        && turretTranslation.getY() > FieldConstants.HUB_FAR_RIGHT_CORNER.getY();

        boolean between = btwnOppHubAndWallX && btwnOppHubAndWallY;
        isBtwnOppHubAndWall = Option.some(between);

        return between;
    }

    public void clearMemoized() {
        isBehindHub = Option.none();
        isOutsideAllianceZone = Option.none();
        isInOpponentZone = Option.none();
        isUnderTrench = Option.none();
        isBehindTower = Option.none();
        isBtwnOppHubAndWall = Option.none();
    }
}
