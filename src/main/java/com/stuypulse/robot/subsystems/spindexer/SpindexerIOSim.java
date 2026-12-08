/************************ PROJECT TRIBECBOT *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.subsystems.spindexer;

import static org.wpilib.units.Units.KilogramSquareMeters;

import com.stuypulse.robot.constants.GlobalSettings;
import com.stuypulse.robot.subsystems.spindexer.SpindexerConstants.SpindexerDeviceIds;
import com.stuypulse.robot.subsystems.spindexer.SpindexerConstants.SpindexerSettings;
import com.stuypulse.robot.util.talonfx.sim.SystemSim;
import com.stuypulse.robot.util.talonfx.sim.TalonFXSimulation;

import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.DCMotorSim;

public class SpindexerIOSim extends SpindexerIOBase {
    private final SystemSim<DCMotorSim> motorSim;
    private final TalonFXSimulation leaderMotor;
    private final TalonFXSimulation followerMotor;

    public SpindexerIOSim() {
        SystemSim<DCMotorSim> motorSim =
                SystemSim.of(
                        new DCMotorSim(
                                Models.singleJointedArmFromPhysicalConstants(
                                        DCMotor.getKrakenX60(2),
                                        SpindexerSettings.J.in(KilogramSquareMeters),
                                        SpindexerSettings.GEAR_RATIO),
                                DCMotor.getKrakenX60(2)));
        TalonFXSimulation leader =
                new TalonFXSimulation(
                        SpindexerDeviceIds.MOTOR_LEAD, SpindexerSettings.GEAR_RATIO, motorSim);

        TalonFXSimulation follower =
                new TalonFXSimulation(
                        SpindexerDeviceIds.MOTOR_FOLLOW, SpindexerSettings.GEAR_RATIO, motorSim);

        super(leader, follower);
        follower.linkToReference(leader);

        this.motorSim = motorSim;
        this.leaderMotor = leader;
        this.followerMotor = follower;
    }

    @Override
    public void updateInputs(SpindexerIOInputs inputs) {
        motorSim.update(GlobalSettings.DT);
        leaderMotor.refresh();
        followerMotor.refresh();

        super.updateInputs(inputs);
    }
}
