/************************ PROJECT ZIXI ************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved.*/
/* This work is licensed under the terms of the MIT license.  */
/**************************************************************/
package com.stuypulse.robot.subsystems.handoff;

import com.stuypulse.robot.subsystems.handoff.HandoffConstants.HandoffDeviceConfigs;
import com.stuypulse.robot.subsystems.handoff.HandoffConstants.HandoffDeviceIds;
import com.stuypulse.robot.util.talonfx.logged.LoggedTalonFX;

public class HandoffIOReal extends HandoffIOBase {

    public HandoffIOReal() {
        final LoggedTalonFX handoffMotorLeader = new LoggedTalonFX(HandoffDeviceIds.LEADER_MOTOR);
        final LoggedTalonFX handoffMotorFollower =
                new LoggedTalonFX(HandoffDeviceIds.FOLLOWER_MOTOR);

        HandoffDeviceConfigs.HANDOFF_MOTOR_CONFIG.configure(handoffMotorLeader);
        HandoffDeviceConfigs.HANDOFF_MOTOR_CONFIG.configure(handoffMotorFollower);
        super(handoffMotorLeader, handoffMotorFollower);
    }
}
