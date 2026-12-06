/************************ PROJECT ZIXI ************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved.*/
/* This work is licensed under the terms of the MIT license.  */
/**************************************************************/
package com.stuypulse.robot.subsystems.superstructure;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.util.Units;

import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

public interface SuperstructureSettings {
    public final double SHOOTER_TOLERANCE_RPM_HIGH = 50.0;
    public final double SHOOTER_TOLERANCE_RPM_LOW = 80.0;
    public final double SHOOTER_SOTM_TOLERANCE_RPM_HIGH = 100.0;
    public final double SHOOTER_SOTM_TOLERANCE_RPM_LOW = 100.0;
    public final double SHOOTER_FOTM_TOLERANCE_RPM_HIGH = 150.0;
    public final double SHOOTER_FOTM_TOLERANCE_RPM_LOW = 250.0;

    public final double IS_EMPTY_RPM_TOLERANCE = 150; // TODO: update IS EMPTY VALUE
    public final double IS_EMPTY_DEBOUNCE_TIME = 0.4; // TODO: update IS EMPTY VALUE

    public final Rotation2d HOOD_TOLERANCE = Rotation2d.fromDegrees(0.5);
    public final Rotation2d HOOD_SOTM_TOLERANCE = Rotation2d.fromDegrees(2);

    interface AngleInterpolation {
        double[][] distanceAngleInterpolationValues = {
            {0.96, Units.degreesToRadians(15)},
            {1.22, Units.degreesToRadians(20)},
            {2.15, Units.degreesToRadians(27)},
            {3.38, Units.degreesToRadians(34)},
            {4.43, Units.degreesToRadians(39)},
            {5.66, Units.degreesToRadians(39)},
            {6.44, Units.degreesToRadians(44)}
        };
    }

    interface RPMInterpolation {
        double[][] distanceRPMInterpolationValues = {
            {0.96, 2800},
            {1.22, 2600.0},
            {2.15, 2805.0},
            {3.38, 3075},
            {4.43, 3350.0},
            {5.66, 3650.0},
            {6.44, 3800.0},
            {8.23, 4500.0} // THIS POINT IS AN EXTRAPOLATION
        };
    }

    interface TOFInterpolation {
        double[][] distanceTOFInterpolationValues = {
            {0.96, 1.055},
            {1.22, 0.965}, // seconds
            {2.15, 1.01},
            {3.38, 1.02},
            {4.43, 1.165},
            {5.50, 1.21},
            {6.44, 1.255},
            {6.6, 1.41},
            {8.23, 1.71} // THIS POINT IS AN EXTRAPOLATION
        };
    }

    interface FerryRPMInterpolation {
        double[][] ferryDistanceRPMInterpolation = {
            // Lab
            // {1, 2000},
            // {5.16, 3000.0},
            // {6.94, 3300.0},
            // {7.87, 3500.0},
            // {9.77, 4000.0},          //TODO: ADD DATA BACK IN COMP
            // {10.694, 4400.0},        //STARTING FROM HERE THE DATA IS EXTRAPOLATED!!!
            // {11.516, 4600.0}
            // comp
            {1, 2000},
            {5.16, 3300.0},
            {6.94, 3600.0},
            {7.87, 3800.0},
            {9.77, 4300.0}, // TODO: ADD DATA BACK IN COMP
            {10.694, 4700.0}, // STARTING FROM HERE THE DATA IS EXTRAPOLATED!!!
            {11.516, 4900.0}
        };
    }

    interface FerryTOFInterpolation {
        double[][] FerryTOFInterpolationInterpolation = {
            {5.16, 1.16},
            {6.94, 1.37},
            {7.87, 1.57},
            {9.77, 1.64},
            {10.694, 1.765}, // extrapolated
            {11.516, 1.838}, // extrapolated
            {12.416, 1.914}, // extrapolated
            {13.316, 1.988}, // extrapolated
            {14.216, 2.060}, // extrapolated
            {15.148, 2.131}, // extrapolated
            {16.54, 2.234}, // extrapolated (field length)
        };
    }

    public interface SOTM {
        public final int MAX_ITERATIONS = 10;
        double TIME_TOLERANCE = 1e-3;
        LoggedNetworkNumber UPDATE_DELAY =
                new LoggedNetworkNumber("Superstructure/SOTM/update delay", 0.05);
    }
}
