/************************ PROJECT ZIXI ************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved.*/
/* This work is licensed under the terms of the MIT license.  */
/**************************************************************/
package com.stuypulse.robot.subsystems.spindexer;

import com.stuypulse.robot.subsystems.spindexer.SpindexerConstants.SpindexerDeviceIds;
import com.stuypulse.robot.subsystems.spindexer.SpindexerConstants.SpindexerMotorConfig;
import com.stuypulse.robot.util.talonfx.logged.LoggedTalonFX;

public class SpindexerIOSim extends SpindexerIOBase {
    // TODO: use TalonFXSimulations
    public SpindexerIOSim() {
        LoggedTalonFX leader = new LoggedTalonFX(SpindexerDeviceIds.MOTOR_LEAD);
        SpindexerMotorConfig.SPINDEXER_MOTOR_CONFIG.configure(leader);

        LoggedTalonFX follower = new LoggedTalonFX(SpindexerDeviceIds.MOTOR_FOLLOW);
        SpindexerMotorConfig.SPINDEXER_MOTOR_CONFIG.configure(follower);

        super(
                new LoggedTalonFX(SpindexerDeviceIds.MOTOR_LEAD),
                new LoggedTalonFX(SpindexerDeviceIds.MOTOR_FOLLOW));
    }
}
