/************************ PROJECT TRIBECBOT *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.subsystems.superstructure.shooter;

import com.stuypulse.robot.constants.GlobalPorts;
import com.stuypulse.robot.subsystems.superstructure.shooter.ShooterConstants.ShooterPorts;
import com.stuypulse.robot.util.talonfx.logged.LoggedTalonFX;

public class ShooterIOReal extends ShooterIOBase {
    public ShooterIOReal() {
        LoggedTalonFX shooterLeaderMotor =
                new LoggedTalonFX(ShooterPorts.MOTOR_LEAD, GlobalPorts.SUBSYSTEMS);
        LoggedTalonFX shooterFollowerMotor =
                new LoggedTalonFX(ShooterPorts.MOTOR_FOLLOW, GlobalPorts.SUBSYSTEMS);
        super(shooterLeaderMotor, shooterFollowerMotor);
    }
}
