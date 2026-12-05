/************************ PROJECT ZIXI ************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved.*/
/* This work is licensed under the terms of the MIT license.  */
/**************************************************************/
package com.stuypulse.robot.subsystems.intake;

import com.stuypulse.robot.subsystems.intake.IntakeConstants.IntakePorts;
import com.stuypulse.robot.util.talonfx.logged.LoggedTalonFX;

public class IntakeIOReal extends IntakeIOBase {
    public IntakeIOReal() {
        super(
                new LoggedTalonFX(IntakePorts.PIVOT),
                new LoggedTalonFX(IntakePorts.ROLLER_LEADER),
                new LoggedTalonFX(IntakePorts.ROLLER_FOLLOWER));
    }
}
