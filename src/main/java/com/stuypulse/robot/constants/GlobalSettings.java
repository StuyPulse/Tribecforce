/************************ PROJECT TRIBECBOT *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.constants;

import static org.wpilib.units.Units.*;

import org.wpilib.framework.RobotBase;
import org.wpilib.units.measure.*;

import java.util.function.BooleanSupplier;
import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;

/** File containing non-subsystem settings for the robot. */
public interface GlobalSettings {
    Time DT = Milliseconds.of(20);

    /**
     * Uses a {@link LoggedNetworkBoolean} for each subsystem to add subsystem toggling
     * functionality from external dashboards.
     */
    interface EnabledSubsystems {
        LoggedNetworkBoolean SWERVE =
                new LoggedNetworkBoolean("/Tuning/Enabled Subsystems/Swerve", true);
        LoggedNetworkBoolean VISION =
                new LoggedNetworkBoolean("/Tuning/Enabled Subsystems/Vision", true);
        LoggedNetworkBoolean HOOD =
                new LoggedNetworkBoolean("Tuning/Enabled Subsystems/Hood", true);
        LoggedNetworkBoolean SHOOTER =
                new LoggedNetworkBoolean("Tuning/Enabled Subsystems/Shooter", true);
        BooleanSupplier TURRET = () -> false;
        LoggedNetworkBoolean INTAKE =
                new LoggedNetworkBoolean("/Tuning/Enabled Subsystems/Intake", true);
        LoggedNetworkBoolean HANDOFF =
                new LoggedNetworkBoolean("/Tuning/Enabled Subsystems/Handoff", true);
        LoggedNetworkBoolean SPINDEXER =
                new LoggedNetworkBoolean("/Tuning/Enabled Subsystems/Spindexer", true);
        LoggedNetworkBoolean LED = new LoggedNetworkBoolean("/Tuning/Enabled Subsystems/LED", true);
    }

    /** What mode the robot is in when running a simulation. */
    RobotMode SIM_MODE = RobotMode.SIM;

    RobotMode CURRENT_MODE = RobotBase.isReal() ? RobotMode.REAL : SIM_MODE;

    enum RobotMode {
        /** Running on a real robot. */
        REAL,

        /** Running in simulation. */
        SIM,

        /** Replaying from a log file. */
        REPLAY
    }
}
