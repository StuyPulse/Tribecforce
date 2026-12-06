/************************ PROJECT ZIXI ************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved.*/
/* This work is licensed under the terms of the MIT license.  */
/**************************************************************/
package com.stuypulse.robot.subsystems.superstructure.shooter;

import com.stuypulse.robot.constants.GlobalPorts;
import com.stuypulse.robot.subsystems.superstructure.shooter.ShooterConstants.ShooterPorts;
import com.stuypulse.robot.util.talonfx.logged.LoggedTalonFX;

public class ShooterIOReal extends ShooterIOBase {
    public ShooterIOReal() {
        LoggedTalonFX shooterLeaderMotor =
                new LoggedTalonFX(ShooterPorts.MOTOR_LEAD, GlobalPorts.SYSTEMCORE);
        LoggedTalonFX shooterFollowerMotor =
                new LoggedTalonFX(ShooterPorts.MOTOR_FOLLOW, GlobalPorts.SYSTEMCORE);
        super(shooterLeaderMotor, shooterFollowerMotor);
    }
}
