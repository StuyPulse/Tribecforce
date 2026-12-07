/************************ PROJECT TRIBECBOT *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.subsystems.intake;

import static org.wpilib.units.Units.KilogramSquareMeters;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Radians;

import com.stuypulse.robot.constants.GlobalSettings;
import com.stuypulse.robot.subsystems.intake.IntakeConstants.IntakePorts;
import com.stuypulse.robot.subsystems.intake.IntakeConstants.IntakeSettings;
import com.stuypulse.robot.util.talonfx.sim.SystemSim;
import com.stuypulse.robot.util.talonfx.sim.TalonFXSimulation;

import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.DCMotorSim;
import org.wpilib.simulation.SingleJointedArmSim;

public class IntakeIOSim extends IntakeIOBase {
    private final SystemSim<SingleJointedArmSim> pivotSystem;
    private final TalonFXSimulation pivotSim;
    private final SystemSim<DCMotorSim> rollersSystem;
    private final TalonFXSimulation rollerLeaderSim;
    private final TalonFXSimulation rollerFollowerSim;

    public IntakeIOSim() {
        SystemSim<SingleJointedArmSim> pivotSystemTemp =
                SystemSim.of(
                        new SingleJointedArmSim(
                                DCMotor.getKrakenX60Foc(1),
                                IntakeSettings.PIVOT_GEAR_RATIO,
                                IntakeSettings.PIVOT_MOI.in(KilogramSquareMeters),
                                IntakeSettings.PIVOT_LENGTH.in(Meters),
                                IntakeSettings.PIVOT_DEPLOY_ANGLE.in(Radians),
                                IntakeSettings.PIVOT_STOW_ANGLE.in(Radians),
                                true,
                                IntakeSettings.PIVOT_STOW_ANGLE.in(Radians)));
        SystemSim<DCMotorSim> rollerSystemTemp =
                SystemSim.of(
                        new DCMotorSim(
                                Models.singleJointedArmFromPhysicalConstants(
                                        DCMotor.getKrakenX60Foc(2), 0.01, 1),
                                DCMotor.getKrakenX60Foc(2)));
        TalonFXSimulation pivotTemp =
                new TalonFXSimulation(
                        IntakePorts.PIVOT, IntakeSettings.PIVOT_GEAR_RATIO, pivotSystemTemp);
        TalonFXSimulation rollerLeaderTemp =
                new TalonFXSimulation(IntakePorts.ROLLER_LEADER, 1, rollerSystemTemp);
        TalonFXSimulation rollerFollowerTemp =
                new TalonFXSimulation(IntakePorts.ROLLER_FOLLOWER, 1, rollerSystemTemp);
        super(pivotTemp, rollerLeaderTemp, rollerFollowerTemp);

        pivotSystem = pivotSystemTemp;
        rollersSystem = rollerSystemTemp;
        pivotSim = pivotTemp;
        rollerLeaderSim = rollerLeaderTemp;
        rollerFollowerSim = rollerFollowerTemp;

        rollerFollowerSim.linkToReference(rollerLeaderSim);
    }

    @Override
    public void updateInputs(IntakeIOInputs inputs) {
        pivotSystem.update(GlobalSettings.DT);
        rollersSystem.update(GlobalSettings.DT);
        pivotSim.refresh();
        rollerLeaderSim.refresh();
        rollerFollowerSim.refresh();

        super.updateInputs(inputs);
    }
}
