/************************ PROJECT TRIBECBOT *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.subsystems.handoff;

import com.stuypulse.robot.constants.GlobalPorts;
import com.stuypulse.robot.subsystems.handoff.HandoffConstants.HandoffDeviceIds;
import com.stuypulse.robot.util.talonfx.logged.LoggedTalonFX;

public class HandoffIOReal extends HandoffIOBase {

    public HandoffIOReal() {
        final LoggedTalonFX handoffMotorLeader =
                new LoggedTalonFX(HandoffDeviceIds.LEADER_MOTOR, GlobalPorts.SYSTEMCORE);
        final LoggedTalonFX handoffMotorFollower =
                new LoggedTalonFX(HandoffDeviceIds.FOLLOWER_MOTOR, GlobalPorts.SYSTEMCORE);

        super(handoffMotorLeader, handoffMotorFollower);
    }
}
