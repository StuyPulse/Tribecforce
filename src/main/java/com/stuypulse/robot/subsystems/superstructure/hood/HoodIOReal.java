/************************ PROJECT ZIXI ************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved.*/
/* This work is licensed under the terms of the MIT license.  */
/**************************************************************/
package com.stuypulse.robot.subsystems.superstructure.hood;

import com.stuypulse.robot.constants.GlobalPorts;
import com.stuypulse.robot.subsystems.superstructure.hood.HoodConstants.HoodPorts;
import com.stuypulse.robot.util.talonfx.logged.LoggedTalonFX;

public class HoodIOReal extends HoodIOBase {
    public HoodIOReal() {
        super(new LoggedTalonFX(HoodPorts.MOTOR, GlobalPorts.SUBSYSTEMS));
    }
}
