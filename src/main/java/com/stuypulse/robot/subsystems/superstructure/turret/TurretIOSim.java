/************************ PROJECT TRIBECBOT *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.subsystems.superstructure.turret;

import static org.wpilib.units.Units.KilogramSquareMeters;

import com.stuypulse.robot.constants.GlobalPorts;
import com.stuypulse.robot.constants.GlobalSettings;
import com.stuypulse.robot.subsystems.superstructure.turret.TurretConstants.TurretPorts;
import com.stuypulse.robot.subsystems.superstructure.turret.TurretConstants.TurretSettings;
import com.stuypulse.robot.util.talonfx.sim.SystemSim;
import com.stuypulse.robot.util.talonfx.sim.TalonFXSimulation;

import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.DCMotorSim;

import com.ctre.phoenix6.hardware.CANcoder;

public class TurretIOSim extends TurretIOBase {
    private final SystemSim<DCMotorSim> turretSim;
    private final TalonFXSimulation turretMotor;
    private final CANcoder encoder17t;
    private final CANcoder encoder18t;

    public TurretIOSim() {
        SystemSim<DCMotorSim> turretSim =
                SystemSim.of(
                        new DCMotorSim(
                                Models.singleJointedArmFromPhysicalConstants(
                                        DCMotor.getKrakenX60Foc(1),
                                        TurretSettings.MOI.in(KilogramSquareMeters),
                                        TurretSettings.GEAR_RATIO_MOTOR_TO_MECH),
                                DCMotor.getKrakenX60Foc(1)));
        TalonFXSimulation turretMotor =
                new TalonFXSimulation(
                        TurretPorts.TURRET_MOTOR,
                        TurretSettings.GEAR_RATIO_MOTOR_TO_MECH,
                        turretSim);
        CANcoder encoder17t = new CANcoder(TurretPorts.ENCODER_17T, GlobalPorts.SUBSYSTEMS);
        CANcoder encoder18t = new CANcoder(TurretPorts.ENCODER_18T, GlobalPorts.SUBSYSTEMS);
        super(turretMotor, encoder17t, encoder18t);
        this.turretSim = turretSim;
        this.turretMotor = turretMotor;
        this.encoder17t = encoder17t;
        this.encoder18t = encoder18t;
    }

    @Override
    public void updateInputs(TurretIOInputs inputs) {
        turretSim.update(GlobalSettings.DT);
        turretMotor.refresh();

        super.updateInputs(inputs);
    }
}
