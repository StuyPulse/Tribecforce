/************************ PROJECT TRIBECBOT *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.constants;

import static org.wpilib.units.Units.*;

import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.units.measure.Distance;

import com.pathplanner.lib.util.FlippingUtil;
import java.util.List;

public interface FieldConstants {
    Field FIELD_LAYOUT = Fields.DEFAULT_FIELD.loadField();
    Distance LENGTH = Meters.of(FIELD_LAYOUT.getFieldLength());
    Distance WIDTH = Meters.of(FIELD_LAYOUT.getFieldWidth());

    Field2d FIELD_2D = new Field2d();

    public static Pose2d transformToOppositeAlliance(Pose2d pose) {
        return FlippingUtil.flipFieldPose(pose);
    }

    public static List<Pose2d> transformToOppositeAlliance(List<Pose2d> poses) {
        return poses.stream().map(FieldConstants::transformToOppositeAlliance).toList();
    }

    Distance TRENCH_HOOD_TOLERANCE = Inches.of(20);

    Pose2d HUB_CENTER = new Pose2d(Inches.of(182.11), WIDTH.div(2), Rotation2d.ZERO);
    Pose2d HUB_FAR_RIGHT_CORNER =
            new Pose2d(Inches.of(205.6), WIDTH.div(2).minus(Inches.of(47 / 2.0)), Rotation2d.ZERO);
    Pose2d HUB_FAR_LEFT_CORNER =
            new Pose2d(Inches.of(205.6), WIDTH.div(2).plus(Inches.of(47 / 2.0)), Rotation2d.ZERO);

    Distance HUB_RADIUS = Inches.of(41.7 / 2.0);

    Distance OPPONENT_ZONE_X = LENGTH.minus(Inches.of(158.6));

    Distance OPPONENT_HUB_DS_X =
            LENGTH.minus(HUB_FAR_LEFT_CORNER.getMeasureX()).plus(HUB_RADIUS.times(2));

    Distance BEHIND_HUB_TOLERANCE_X = Inches.of(144); // To extend the triangle vertex
    Distance BEHIND_HUB_TOLERANCE_Y =
            Inches.of(12).plus(Inches.of(2)); // To extend base of triangle (colinear with back hub)

    Pose2d BEHIND_HUB_TRIANGLE_VERTEX =
            new Pose2d(
                    Inches.of(182.11).plus(BEHIND_HUB_TOLERANCE_X), WIDTH.div(2), Rotation2d.ZERO);

    Pose2d TOWER_FAR_CENTER = new Pose2d(Inches.of(42.0), Inches.of(147.47), Rotation2d.ZERO);
    Pose2d TOWER_FAR_RIGHT =
            new Pose2d(Inches.of(42.0), Inches.of(147.47 - 23.5 - 10), Rotation2d.ZERO);
    Pose2d TOWER_FAR_LEFT =
            new Pose2d(Inches.of(42.0), Inches.of(147.47 + 23.5 - 5 + 3.5), Rotation2d.ZERO);
    Distance TOWER_BAR_DISPLACEMENT = Inches.of(11.38);
    Distance DISTANCE_TO_RUNGS =
            Inches.of(20); // placeholder value, how far away in terms of y-cord from the rung

    Pose2d INNER_LEFT_FERRY_ZONE =
            new Pose2d(Inches.of(31.5), WIDTH.minus(Inches.of(34.5 - 48)), Rotation2d.ZERO);

    Pose2d INNER_RIGHT_FERRY_ZONE =
            new Pose2d(Inches.of(20.75), Inches.of(76 + 48), Rotation2d.ZERO);

    Pose2d OUTER_LEFT_FERRY_ZONE =
            new Pose2d(Inches.of(31.5), WIDTH.minus(Inches.of(34.5)), Rotation2d.ZERO);

    Pose2d OUTER_RIGHT_FERRY_ZONE = new Pose2d(Inches.of(20.75), Inches.of(76), Rotation2d.ZERO);

    Distance FERRY_SWITCH_TRIGGER_METERS_FROM_EDGE = Inches.of(75);

    public static Pose2d getFerryZonePose(Pose2d robot) {
        double fieldMidY = FIELD_LAYOUT.getFieldWidth() / 2.0;

        if (robot.getY() > fieldMidY) {
            if (WIDTH.minus(FERRY_SWITCH_TRIGGER_METERS_FROM_EDGE).lt(robot.getMeasureY())) {
                return INNER_LEFT_FERRY_ZONE;
            } else {
                return OUTER_LEFT_FERRY_ZONE;
            }
        } else {
            if (FERRY_SWITCH_TRIGGER_METERS_FROM_EDGE.gt(robot.getMeasureY())) {
                return INNER_RIGHT_FERRY_ZONE;
            } else {
                return OUTER_RIGHT_FERRY_ZONE;
            }
        }
    }

    /** * TRENCH COORDINATES ** */
    interface AllianceLeftTrench {
        Pose2d leftEdge = new Pose2d(Inches.of(182.11), WIDTH, Rotation2d.ZERO);
        Pose2d rightEdge =
                new Pose2d(Inches.of(182.11), WIDTH.minus(Inches.of(50.59)), Rotation2d.ZERO);
    }

    interface AllianceRightTrench {
        Pose2d leftEdge = new Pose2d(Inches.of(182.11), Inches.of(50.59), Rotation2d.ZERO);
        Pose2d rightEdge = new Pose2d(Inches.of(182.11), Inches.zero(), Rotation2d.ZERO);
    }

    // OPPONENT SIDE, BUT LEFT/RIGHT RELATIVE TO YOUR ALLIANCE POV
    interface OpponentLeftTrench {
        Pose2d leftEdge = new Pose2d(LENGTH.minus(Inches.of(182.11)), WIDTH, Rotation2d.ZERO);
        Pose2d rightEdge =
                new Pose2d(
                        LENGTH.minus(Inches.of(182.11)),
                        WIDTH.minus(Inches.of(50.59)),
                        Rotation2d.ZERO);
    }

    // OPPONENT SIDE, BUT LEFT/RIGHT RELATIVE TO YOUR ALLIANCE POV
    interface OpponentRightTrench {
        Pose2d leftEdge =
                new Pose2d(LENGTH.minus(Inches.of(182.11)), Inches.of(50.59), Rotation2d.ZERO);
        Pose2d rightEdge =
                new Pose2d(LENGTH.minus(Inches.of(182.11)), Inches.zero(), Rotation2d.ZERO);
    }
}
