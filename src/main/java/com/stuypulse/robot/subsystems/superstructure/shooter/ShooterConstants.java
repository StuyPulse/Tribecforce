/************************ PROJECT ZIXI ************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved.*/
/* This work is licensed under the terms of the MIT license.  */
/**************************************************************/
package com.stuypulse.robot.subsystems.superstructure.shooter;

import static org.wpilib.units.Units.*;

import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;
import org.wpilib.units.measure.*;

public interface ShooterConstants {
    interface ShooterSettings {
        double IS_SHOOTING_CURRENT = 25.0;
        
        double GEAR_RATIO = 1.0;
        Distance FLYWHEEL_RADIUS = Inches.of(3.965 / 2.0);

        public interface Setpoints {
            LoggedNetworkNumber MANUAL_OVERRIDE = new LoggedNetworkNumber("Tuning/InterpolationTesting/Shoot State Target RPM", 3863.0);

            AngularVelocity REVERSE = RPM.zero();
            AngularVelocity KB = RPM.of(2675.0);
            AngularVelocity LEFT_CORNER = RPM.of(3650.0);
            AngularVelocity RIGHT_CORNER = RPM.of(3650.0);
        }
    }

    interface ShooterGains {
        double kP = 10.5;
        double kI = 0.0;
        double kD = 0.0;

        double kS = 2.47;
        double kV = 0.01775;
        double kA = 0.0;
    }
}
