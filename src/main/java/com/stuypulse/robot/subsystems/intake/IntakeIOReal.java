/************************ PROJECT TRIBECBOT *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.subsystems.intake;

import com.stuypulse.robot.constants.GlobalPorts;
import com.stuypulse.robot.subsystems.intake.IntakeConstants.IntakePorts;
import com.stuypulse.robot.util.talonfx.logged.LoggedTalonFX;

public class IntakeIOReal extends IntakeIOBase {
    public IntakeIOReal() {
        super(
                new LoggedTalonFX(IntakePorts.PIVOT, GlobalPorts.SYSTEMCORE),
                new LoggedTalonFX(IntakePorts.ROLLER_LEADER, GlobalPorts.SYSTEMCORE),
                new LoggedTalonFX(IntakePorts.ROLLER_FOLLOWER, GlobalPorts.SYSTEMCORE));
    }
}
