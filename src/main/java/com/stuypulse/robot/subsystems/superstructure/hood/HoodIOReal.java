/************************ PROJECT TRIBECBOT *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.subsystems.superstructure.hood;

import com.stuypulse.robot.constants.GlobalPorts;
import com.stuypulse.robot.subsystems.superstructure.hood.HoodConstants.HoodPorts;
import com.stuypulse.robot.util.talonfx.logged.LoggedTalonFX;

public class HoodIOReal extends HoodIOBase {
    public HoodIOReal() {
        super(new LoggedTalonFX(HoodPorts.MOTOR, GlobalPorts.SUBSYSTEMS));
    }
}
