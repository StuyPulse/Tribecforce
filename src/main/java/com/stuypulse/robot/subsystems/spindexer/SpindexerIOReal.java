/************************ PROJECT TRIBECBOT *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.subsystems.spindexer;

import com.stuypulse.robot.constants.GlobalPorts;
import com.stuypulse.robot.subsystems.spindexer.SpindexerConstants.SpindexerDeviceIds;
import com.stuypulse.robot.util.talonfx.logged.LoggedTalonFX;

public class SpindexerIOReal extends SpindexerIOBase {
    public SpindexerIOReal() {
        LoggedTalonFX leader =
                new LoggedTalonFX(SpindexerDeviceIds.MOTOR_LEAD, GlobalPorts.SWERVE_SPINDEXER_LED);
        LoggedTalonFX follower =
                new LoggedTalonFX(
                        SpindexerDeviceIds.MOTOR_FOLLOW, GlobalPorts.SWERVE_SPINDEXER_LED);

        super(leader, follower);
    }
}
