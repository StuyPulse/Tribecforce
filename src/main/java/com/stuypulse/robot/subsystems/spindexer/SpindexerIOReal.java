/************************ PROJECT ZIXI ************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved.*/
/* This work is licensed under the terms of the MIT license.  */
/**************************************************************/
package com.stuypulse.robot.subsystems.spindexer;

import com.stuypulse.robot.constants.GlobalPorts;
import com.stuypulse.robot.subsystems.spindexer.SpindexerConstants.SpindexerDeviceIds;
import com.stuypulse.robot.util.talonfx.logged.LoggedTalonFX;

public class SpindexerIOReal extends SpindexerIOBase {
    public SpindexerIOReal() {
        LoggedTalonFX leader =
                new LoggedTalonFX(SpindexerDeviceIds.MOTOR_LEAD, GlobalPorts.SYSTEMCORE);
        LoggedTalonFX follower =
                new LoggedTalonFX(SpindexerDeviceIds.MOTOR_FOLLOW, GlobalPorts.SYSTEMCORE);

        super(leader, follower);
    }
}
