/************************ PROJECT TRIBECBOT *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.util.superstructure;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Radians;

import com.stuypulse.robot.Robot;
import com.stuypulse.robot.subsystems.superstructure.turret.TurretConstants;

import org.wpilib.math.geometry.Translation2d;
import org.wpilib.units.measure.Angle;

public class TurretAngleCalculator {
    private static final double MAX_ANGLE_DEGREES =
            TurretConstants.TurretSettings.MAX_THEORETICAL_ROTATION.in(Degrees);
    private static final double MIN_ANGLE_DEGREES =
            TurretConstants.TurretSettings.MIN_THEORETICAL_ROTATION.in(Degrees);
    private static final double RESOLUTION =
            TurretConstants.TurretSettings.RESOLUTION_OF_ABSOLUTE_ENCODER;
    private static final int NUM_POINTS =
            (int) ((MAX_ANGLE_DEGREES - MIN_ANGLE_DEGREES) / RESOLUTION);
    private static int leastDistanceIndex = 0;

    private static final double[] mechanismAngles = new double[NUM_POINTS];
    private static final double[] ARRAY_17T = generateEncoderValues(17);
    private static final double[] ARRAY_18T = generateEncoderValues(18);

    private static double[] generateEncoderValues(int teeth) {
        double[] values = new double[NUM_POINTS];
        double gearRatio = 1.0 * TurretConstants.TurretSettings.BigGear.TEETH / teeth;
        int i = 0;

        for (double angle = MIN_ANGLE_DEGREES; angle < MAX_ANGLE_DEGREES; angle += RESOLUTION) {
            mechanismAngles[i] = angle;
            values[i] = (((angle * gearRatio) % 360.0) + 360.0) % 360.0;
            i++;
        }

        return values;
    }

    public static Angle getAbsoluteAngle(
            double encoder17tValueDegrees, double encoder18tValueDegrees) {
        double leastDistance = Double.MAX_VALUE;
        for (int i = 0; i < NUM_POINTS; i++) {
            double diff17 = Math.abs(encoder17tValueDegrees - ARRAY_17T[i]);
            double diff18 = Math.abs(encoder18tValueDegrees - ARRAY_18T[i]);

            diff17 = Math.min(diff17, 360.0 - diff17);
            diff18 = Math.min(diff18, 360.0 - diff18);

            double distance17 = diff17 * diff17;
            double distance18 = diff18 * diff18;

            double distance = distance17 + distance18;

            if (distance < leastDistance) {
                leastDistance = distance;
                leastDistanceIndex = i;
            }
        }

        return Degrees.of(mechanismAngles[leastDistanceIndex]);
    }

    public static Angle getAbsoluteAngle(Angle encoder17tValue, Angle encoder18tValue) {
        return TurretAngleCalculator.getAbsoluteAngle(
                encoder17tValue.in(Degrees), encoder18tValue.in(Degrees));
    }

    public static int lowestDistanceIndex() {
        return leastDistanceIndex;
    }

    public static Angle getPointAtTargetAngle(
            Translation2d targetTranslation, Translation2d turretTranslation, Angle robotHeading) {
        // https://www.youtube.com/watch?v=_VuZZ9_58Wg

        double yaw =
                Math.atan2(
                        targetTranslation.getY() - turretTranslation.getY(),
                        targetTranslation.getX() - turretTranslation.getX());

        // calculate with doubles to avoid overhead
        double targetAngle =
                Robot.isReal() ? -yaw + robotHeading.in(Radians) : yaw - robotHeading.in(Radians);

        return Radians.of(targetAngle);
    }
}
