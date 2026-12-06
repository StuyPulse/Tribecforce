package com.stuypulse.robot.util.superstructure;

import static org.wpilib.units.Units.Meters;

import java.util.Optional;
import java.util.function.Supplier;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

import com.stuypulse.robot.constants.FieldConstants;

public class ConstraintCalculator {
    private final Supplier<Pose2d> turretPoseSupplier;
    private final Supplier<Pose2d> swervePoseSupplier;

    public ConstraintCalculator(Supplier<Pose2d> turretPoseSupplier, Supplier<Pose2d> swervePoseSupplier) {
        this.turretPoseSupplier = turretPoseSupplier;
        this.swervePoseSupplier = swervePoseSupplier;
    }

    // SUPERSTRUCTURE
    //TODO: might wanna change some of these initialized values like isBehindTower indicates that we are in the alliance zone 
    private Optional<Boolean> isBehindHub = Optional.empty();
    private Optional<Boolean> isOutsideAllianceZone = Optional.empty();
    private Optional<Boolean> isInOpponentZone = Optional.empty();
    private Optional<Boolean> isUnderTrench = Optional.empty();
    private Optional<Boolean> isBehindTower = Optional.empty();
    private Optional<Boolean> isBtwnOppHubAndWall = Optional.empty();

    public boolean isUnderTrench() {
        if (isUnderTrench.isEmpty()) {
            Translation2d turretTranslation = turretPoseSupplier.get().getTranslation();

            boolean isBetweenRightTrenchesY = FieldConstants.AllianceRightTrench.rightEdge.getY() < turretTranslation.getY()
                    && FieldConstants.AllianceRightTrench.leftEdge.getY() > turretTranslation.getY();

            boolean isBetweenLeftTrenchesY = FieldConstants.AllianceLeftTrench.rightEdge.getY() < turretTranslation.getY()
                    && FieldConstants.AllianceLeftTrench.leftEdge.getY() > turretTranslation.getY();

            boolean isUnderAllianceTrenchX = Math.abs(turretTranslation.getX() - FieldConstants.AllianceRightTrench.rightEdge.getX()) < FieldConstants.TRENCH_HOOD_TOLERANCE.in(Meters);

            boolean isUnderOpponentTrenchX = Math.abs(turretTranslation.getX() - FieldConstants.OpponentRightTrench.rightEdge.getX()) < FieldConstants.TRENCH_HOOD_TOLERANCE.in(Meters);

            boolean isUnderTrench = (isBetweenRightTrenchesY || isBetweenLeftTrenchesY)
                    && (isUnderAllianceTrenchX || isUnderOpponentTrenchX);

            this.isUnderTrench = Optional.of(isUnderTrench);
        }

        return isUnderTrench.get();
    }

    public boolean isInOpponentZone() {
        if (isInOpponentZone.isEmpty()) {
            Translation2d turretTranslation = turretPoseSupplier.get().getTranslation();
            isInOpponentZone = Optional.of(turretTranslation.getX() > FieldConstants.OPPONENT_ZONE_X.in(Meters));
        }
        return isInOpponentZone.get();
    }

    public boolean isBehindTower() {
        if (isBehindTower.isEmpty()) {
            boolean withinTowerX = swervePoseSupplier.get().getTranslation().getX() < FieldConstants.TOWER_FAR_CENTER.getX();
            Translation2d turretTranslation = turretPoseSupplier.get().getTranslation();
            boolean withinTowerY = FieldConstants.TOWER_FAR_RIGHT.getY() < turretTranslation.getY()
                    && turretTranslation.getY() < FieldConstants.TOWER_FAR_LEFT.getY();
            isBehindTower = Optional.of(withinTowerX && withinTowerY);
        }

        return isBehindTower.get();
    }

    /**
     * Checks whether the robot turret pose is behind the hub or not in the
     * neutral zone. For stopping ferrying to prevent fuel hitting the hub.
     *
     * @return true if robot turret pose is behind the hub.
     */
    public boolean isBehindHub() {
        if (isBehindHub.isEmpty()) {
            // === TRIANGLE === (CUSTOM VERTEX)
            Translation2d turretTranslation = turretPoseSupplier.get().getTranslation();

            boolean behindHubX = FieldConstants.HUB_FAR_LEFT_CORNER.getX() < turretTranslation.getX();
            // && turretTranslation.getX() < FieldConstants.hubFarLeftCorner.getX() + FieldConstants.hubToleranceX; // With this line the triangle will be cut to more like a trapezoid.

            Pose2d hubFarLeftCornerWithTolerance = new Pose2d(FieldConstants.HUB_FAR_LEFT_CORNER.getMeasureX(), FieldConstants.HUB_FAR_LEFT_CORNER.getMeasureY().plus(FieldConstants.BEHIND_HUB_TOLERANCE_Y), Rotation2d.ZERO);
            Pose2d hubFarRightCornerWithTolerance = new Pose2d(FieldConstants.HUB_FAR_RIGHT_CORNER.getMeasureX(), FieldConstants.HUB_FAR_RIGHT_CORNER.getMeasureY().minus(FieldConstants.BEHIND_HUB_TOLERANCE_Y), Rotation2d.ZERO);

            // Find point on triangle using the point-slope formula (of the line constructed by the hub corner pose and ferry pose)
            // y = (slope)(robotX - hubCornerX) + (hubCornerY)
            // where the slope = (hubCornerY - vertexY)/(hubCornerX - vertexX)
            double leftY = ((hubFarLeftCornerWithTolerance.getY() - FieldConstants.BEHIND_HUB_TRIANGLE_VERTEX.getY())
                    / (hubFarLeftCornerWithTolerance.getX() - FieldConstants.BEHIND_HUB_TRIANGLE_VERTEX.getX())) // (Slope)
                    * (turretTranslation.getX() - hubFarLeftCornerWithTolerance.getX()) + hubFarLeftCornerWithTolerance.getY(); // *(robotX - hubCornerX) + (hubCornerY)
            double rightY = ((hubFarRightCornerWithTolerance.getY() - FieldConstants.BEHIND_HUB_TRIANGLE_VERTEX.getY())
                    / (hubFarRightCornerWithTolerance.getX() - FieldConstants.BEHIND_HUB_TRIANGLE_VERTEX.getX())) // (Slope)
                    * (turretTranslation.getX() - hubFarRightCornerWithTolerance.getX()) + hubFarRightCornerWithTolerance.getY(); // *(robotX - hubCornerX) + (hubCornerY)

            // Debug:
            // leftBehindHubYPlublisher.set(new Pose2d(getTurretPose().getX(), leftY, Rotation2d.ZERO));
            // rightBehindHubYPlublisher.set(new Pose2d(getTurretPose().getX(), rightY, Rotation2d.ZERO));
            // vertexBehindHubPublisher.set(FieldConstants.BEHIND_HUB_TRIANGLE_VERTEX);

            boolean withinHubY = rightY < turretTranslation.getY()
                    && turretTranslation.getY() < leftY;

            isBehindHub = Optional.of(behindHubX && withinHubY);

            // === TRIANGLE === (FROM FERRY ZONES):
            // Translation2d turretTranslation = getTurretPose().getTranslation();
            // boolean behindHubX = FieldConstants.hubFarLeftCorner.getX() < turretTranslation.getX();
            // 		// && turretTranslation.getX() < FieldConstants.hubFarLeftCorner.getX() + FieldConstants.hubToleranceX; // With this line the triangle will be cut to more like a trapezoid.
            // // Find point on triangle using the point-slope formula (of the line constructed by the hub corner pose and ferry pose)
            // // y = (slope)(robotX - hubCornerX) + (hubCornerY)
            // // where the slope = (hubCornerY - ferryY)/(hubCornerX - ferryX)
            // double leftY = ((FieldConstants.hubFarLeftCorner.getY() - FieldConstants.leftFerryZone.getY())/(FieldConstants.hubFarLeftCorner.getX() - FieldConstants.leftFerryZone.getX())) // (Slope)
            // 				* (turretTranslation.getX() - FieldConstants.hubFarLeftCorner.getX()) + FieldConstants.hubFarLeftCorner.getY(); // *(robotX - hubCornerX) + (hubCornerY)
            // double rightY = ((FieldConstants.hubFarRightCorner.getY() - FieldConstants.rightFerryZone.getY())/(FieldConstants.hubFarRightCorner.getX() - FieldConstants.rightFerryZone.getX())) // (Slope)
            // 				* (turretTranslation.getX() - FieldConstants.hubFarRightCorner.getX()) + FieldConstants.hubFarRightCorner.getY(); // *(robotX - hubCornerX) + (hubCornerY)
            // leftBehindHubYPlublisher.set(new Pose2d(getTurretPose().getX(), leftY - FieldConstants.hubToleranceY, Rotation2d.ZERO));
            // rightBehindHubYPlublisher.set(new Pose2d(getTurretPose().getX(), rightY + FieldConstants.hubToleranceY, Rotation2d.ZERO));
            // boolean withinHubY = rightY + FieldConstants.hubToleranceY < getTurretPose().getY()
            // 					&& getTurretPose().getY() < leftY - FieldConstants.hubToleranceY;
            // return behindHubX && withinHubY;
            // === RECTANGLE ===:
            // Translation2d turretTranslation = getTurretPose().getTranslation();
            // boolean behindHubX = FieldConstants.hubFarLeftCorner.getX() < turretTranslation.getX()
            // 		&& turretTranslation.getX() < FieldConstants.hubFarLeftCorner.getX() + FieldConstants.hubToleranceX;
            // boolean withinHubY = FieldConstants.hubFarRightCorner.getY() + FieldConstants.hubToleranceY < getTurretPose().getY()
            // 		&& getTurretPose().getY() < FieldConstants.hubFarLeftCorner.getY() - FieldConstants.hubToleranceY;
            // return behindHubX && withinHubY;
        }

        return isBehindHub.get();
    }

    public boolean isOutsideAllianceZone() {
        if (isOutsideAllianceZone.isEmpty()) {
            isOutsideAllianceZone = Optional.of(swervePoseSupplier.get().getX() > FieldConstants.AllianceRightTrench.rightEdge.getX() + FieldConstants.TRENCH_HOOD_TOLERANCE.in(Meters));
        }

        return isOutsideAllianceZone.get();
    }

    public boolean isBtwnOppHubAndWall() {
        if (!isBtwnOppHubAndWall.isEmpty()) {
            return isBtwnOppHubAndWall.get();
        }

        Translation2d turretTranslation = turretPoseSupplier.get().getTranslation();

        boolean btwnOppHubAndWallX = turretTranslation.getX() < FieldConstants.FIELD_LAYOUT.getFieldLength() && turretTranslation.getX() > FieldConstants.OPPONENT_HUB_DS_X.in(Meters);
        boolean btwnOppHubAndWallY = turretTranslation.getY() < FieldConstants.HUB_FAR_LEFT_CORNER.getY() && turretTranslation.getY() > FieldConstants.HUB_FAR_RIGHT_CORNER.getY();

        isBtwnOppHubAndWall = Optional.of(btwnOppHubAndWallX && btwnOppHubAndWallY);

        return isBtwnOppHubAndWall.get();
    }

    public void clearMemoized() {
        isBehindHub = Optional.empty();
        isOutsideAllianceZone = Optional.empty();
        isInOpponentZone = Optional.empty();
        isUnderTrench = Optional.empty();
        isBehindTower = Optional.empty();
        isBtwnOppHubAndWall = Optional.empty();
    }
}
