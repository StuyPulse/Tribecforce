/************************ PROJECT ZIXI ************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved.*/
/* This work is licensed under the terms of the MIT license.  */
/**************************************************************/
package com.stuypulse.robot.subsystems.handoff;

import com.stuypulse.robot.constants.GlobalSettings;
import com.stuypulse.robot.subsystems.handoff.HandoffConstants.HandoffDeviceIds;

import com.ctre.phoenix6.hardware.TalonFX;

public class HandoffIOReal extends HandoffIOBase {

    public HandoffIOReal() {
        final TalonFX handoffMotorLeader =
                new TalonFX(HandoffDeviceIds.LEADER_MOTOR, GlobalSettings.RIO);
        final TalonFX handoffMotorFollower =
                new TalonFX(HandoffDeviceIds.FOLLOWER_MOTOR, GlobalSettings.RIO);
        super(handoffMotorLeader, handoffMotorFollower);
    }
}
