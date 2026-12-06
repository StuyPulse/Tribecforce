/************************ PROJECT ZIXI ************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved.*/
/* This work is licensed under the terms of the MIT license.  */
/**************************************************************/
package com.stuypulse.robot.constants;

import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.util.Units;
import org.wpilib.smartdashboard.Field2d;

import com.pathplanner.lib.util.FlippingUtil;
import java.util.List;

public interface FieldConstants {
    Field FIELD_LAYOUT = Fields.DEFAULT_FIELD.loadField();
    Field2d FIELD_2D = new Field2d();

    public static Pose2d transformToOppositeAlliance(Pose2d pose) {
        return FlippingUtil.flipFieldPose(pose);
    }

    public static List<Pose2d> transformToOppositeAlliance(List<Pose2d> poses) {
        return poses.stream().map(FieldConstants::transformToOppositeAlliance).toList();
    }

    double TRENCH_HOOD_TOLERANCE = Units.inchesToMeters(20);

    Pose2d HUB_CENTER =
            new Pose2d(Units.inchesToMeters(182.11), FIELD_LAYOUT.getFieldWidth() / 2.0, new Rotation2d());
    Pose2d HUB_FAR_RIGHT_CORNER =
            new Pose2d(
                    Units.inchesToMeters(205.6),
                    FIELD_LAYOUT.getFieldWidth() / 2.0 - Units.inchesToMeters(47 / 2.0),
                    Rotation2d.ZERO);
    Pose2d HUB_FAR_LEFT_CORNER =
            new Pose2d(
                    Units.inchesToMeters(205.6),
                    FIELD_LAYOUT.getFieldWidth() / 2.0 + Units.inchesToMeters(47 / 2.0),
                    Rotation2d.ZERO);

    double HUB_RADIUS = Units.inchesToMeters(41.7 / 2.0);

    double OPPONENT_ZONE_X = FIELD_LAYOUT.getFieldLength() - Units.inchesToMeters(158.6);

    double OPPONENT_HUB_DS_X = FIELD_LAYOUT.getFieldLength() - HUB_FAR_LEFT_CORNER.getX() + 2.0 * HUB_RADIUS;

    double BEHIND_HUB_TOLERANCE_X = Units.inchesToMeters(144); // To extend the triangle vertex
    double BEHIND_HUB_TOLERANCE_Y =
            Units.inchesToMeters(12)
                    + Units.inchesToMeters(
                            2); // To extend base of triangle (colinear with back hub)

    Pose2d BEHIND_HUB_TRIANGLE_VERTEX =
            new Pose2d(
                    Units.inchesToMeters(182.11) + BEHIND_HUB_TOLERANCE_X,
                    FIELD_LAYOUT.getFieldWidth() / 2.0,
                    Rotation2d.ZERO);

    Pose2d TOWER_FAR_CENTER = new Pose2d(Units.inchesToMeters(42.0), Units.inchesToMeters(147.47), new Rotation2d());
    Pose2d TOWER_FAR_RIGHT = new Pose2d(Units.inchesToMeters(42.0), Units.inchesToMeters(147.47 - 23.5 - 10), new Rotation2d());
    Pose2d TOWER_FAR_LEFT = new Pose2d(Units.inchesToMeters(42.0), Units.inchesToMeters(147.47 + 23.5 - 5 + 3.5), new Rotation2d());
    double TOWER_BAR_DISPLACEMENT = Units.inchesToMeters(11.38);
    double DISTANCE_TO_RUNGS = Units.inchesToMeters(20); // placeholder value, how far away in terms of y-cord from the rung

    Pose2d INNER_LEFT_FERRY_ZONE =
            new Pose2d(
                    Units.inchesToMeters(31.5),
                    FIELD_LAYOUT.getFieldWidth() - Units.inchesToMeters(34.5) - Units.inchesToMeters(48),
                    new Rotation2d());

    Pose2d INNER_RIGHT_FERRY_ZONE =
            new Pose2d(
                    Units.inchesToMeters(20.75),
                    Units.inchesToMeters(76) + Units.inchesToMeters(48),
                    new Rotation2d());

    Pose2d OUTER_LEFT_FERRY_ZONE =
            new Pose2d(
                    Units.inchesToMeters(31.5),
                    FIELD_LAYOUT.getFieldWidth() - Units.inchesToMeters(34.5),
                    new Rotation2d());

    Pose2d OUTER_RIGHT_FERRY_ZONE =
            new Pose2d(Units.inchesToMeters(20.75), Units.inchesToMeters(76), new Rotation2d());

    double FERRY_SWITCH_TRIGGER_METERS_FROM_EDGE = Units.inchesToMeters(75);

    public static Pose2d getFerryZonePose(Pose2d robot) {
        double fieldMidY = FIELD_LAYOUT.getFieldWidth() / 2.0;

        if (robot.getY() > fieldMidY) {
            if (robot.getY() > FIELD_LAYOUT.getFieldWidth() - FERRY_SWITCH_TRIGGER_METERS_FROM_EDGE) {
                return INNER_LEFT_FERRY_ZONE;
            } else {
                return OUTER_LEFT_FERRY_ZONE;
            }
        } else {
            if (robot.getY() < FERRY_SWITCH_TRIGGER_METERS_FROM_EDGE) {
                return INNER_RIGHT_FERRY_ZONE;
            } else {
                return OUTER_RIGHT_FERRY_ZONE;
            }
        }
    }

    /**
     * * TRENCH COORDINATES **
     */
    interface AllianceLeftTrench {
        Pose2d leftEdge = new Pose2d(Units.inchesToMeters(182.11), FIELD_LAYOUT.getFieldWidth(), new Rotation2d());
        Pose2d rightEdge = new Pose2d(Units.inchesToMeters(182.11), FIELD_LAYOUT.getFieldWidth() - Units.inchesToMeters(50.59), new Rotation2d());
    }

    interface AllianceRightTrench {
        Pose2d leftEdge = new Pose2d(Units.inchesToMeters(182.11), Units.inchesToMeters(50.59), new Rotation2d());
        Pose2d rightEdge = new Pose2d(Units.inchesToMeters(182.11), Units.inchesToMeters(0), new Rotation2d());
    }

    // OPPONENT SIDE, BUT LEFT/RIGHT RELATIVE TO YOUR ALLIANCE POV
    interface OpponentLeftTrench {
        Pose2d leftEdge = new Pose2d(FIELD_LAYOUT.getFieldLength() - Units.inchesToMeters(182.11), FIELD_LAYOUT.getFieldWidth(), new Rotation2d());
        Pose2d rightEdge = new Pose2d(FIELD_LAYOUT.getFieldLength() - Units.inchesToMeters(182.11), FIELD_LAYOUT.getFieldWidth() - Units.inchesToMeters(50.59), new Rotation2d());
    }

    // OPPONENT SIDE, BUT LEFT/RIGHT RELATIVE TO YOUR ALLIANCE POV
    interface OpponentRightTrench {
        Pose2d leftEdge = new Pose2d(FIELD_LAYOUT.getFieldLength() - Units.inchesToMeters(182.11), Units.inchesToMeters(50.59), new Rotation2d());
        Pose2d rightEdge = new Pose2d(FIELD_LAYOUT.getFieldLength() - Units.inchesToMeters(182.11), Units.inchesToMeters(0), new Rotation2d());
    }
}
