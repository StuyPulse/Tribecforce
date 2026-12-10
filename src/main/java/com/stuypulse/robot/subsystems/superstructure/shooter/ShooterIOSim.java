/************************ PROJECT TRIBECBOT *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.subsystems.superstructure.shooter;

import static org.wpilib.units.Units.KilogramSquareMeters;

import com.stuypulse.robot.constants.GlobalSettings;
import com.stuypulse.robot.subsystems.superstructure.shooter.ShooterConstants.ShooterPorts;
import com.stuypulse.robot.subsystems.superstructure.shooter.ShooterConstants.ShooterSettings;
import com.stuypulse.robot.util.talonfx.sim.SystemSim;
import com.stuypulse.robot.util.talonfx.sim.TalonFXSimulation;

import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.FlywheelSim;

public class ShooterIOSim extends ShooterIOBase {
    private final SystemSim<FlywheelSim> shooterSim;
    private final TalonFXSimulation shooterLeaderMotor;
    private final TalonFXSimulation shooterFollowerMotor;

    public ShooterIOSim() {
        SystemSim<FlywheelSim> shooterSim =
                SystemSim.of(
                        new FlywheelSim(
                                Models.flywheelFromPhysicalConstants(
                                        DCMotor.getKrakenX44Foc(2),
                                        ShooterSettings.MOI.in(KilogramSquareMeters),
                                        ShooterSettings.GEAR_RATIO),
                                DCMotor.getKrakenX44Foc(2)));
        TalonFXSimulation shooterLeaderMotor =
                new TalonFXSimulation(
                        ShooterPorts.MOTOR_LEAD, ShooterSettings.GEAR_RATIO, shooterSim);
        TalonFXSimulation shooterFollowerMotor =
                new TalonFXSimulation(
                        ShooterPorts.MOTOR_FOLLOW, ShooterSettings.GEAR_RATIO, shooterSim);
        super(shooterLeaderMotor, shooterFollowerMotor);
        this.shooterSim = shooterSim;
        this.shooterLeaderMotor = shooterLeaderMotor;
        this.shooterFollowerMotor = shooterFollowerMotor;
    }

    @Override
    public void updateInputs(ShooterIOInputs inputs) {
        shooterSim.update(GlobalSettings.DT);
        this.shooterLeaderMotor.refresh();
        this.shooterFollowerMotor.refresh();

        super.updateInputs(inputs);
    }
}
