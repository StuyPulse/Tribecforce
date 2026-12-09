/************************ PROJECT TRIBECBOT *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.subsystems.superstructure.turret;

import com.stuypulse.robot.constants.GlobalPorts;
import com.stuypulse.robot.subsystems.superstructure.turret.TurretConstants.TurretPorts;
import com.stuypulse.robot.util.talonfx.logged.LoggedTalonFX;

import com.ctre.phoenix6.hardware.CANcoder;

public class TurretIOReal extends TurretIOBase {
    public TurretIOReal() {
        super(
                new LoggedTalonFX(TurretPorts.TURRET_MOTOR, GlobalPorts.SUBSYSTEMS),
                new CANcoder(TurretPorts.ENCODER_17T, GlobalPorts.SUBSYSTEMS),
                new CANcoder(TurretPorts.ENCODER_18T, GlobalPorts.SUBSYSTEMS));
    }
}
