/************************ PROJECT ZIXI ************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved.*/
/* This work is licensed under the terms of the MIT license.  */
/**************************************************************/
package com.stuypulse.robot.subsystems.spindexer;

import static org.wpilib.units.Units.KilogramSquareMeters;

import com.stuypulse.robot.constants.GlobalSettings;
import com.stuypulse.robot.subsystems.spindexer.SpindexerConstants.SpindexerDeviceIds;
import com.stuypulse.robot.subsystems.spindexer.SpindexerConstants.SpindexerMotorConfig;
import com.stuypulse.robot.subsystems.spindexer.SpindexerConstants.SpindexerSettings;
import com.stuypulse.robot.util.talonfx.sim.SystemSim;
import com.stuypulse.robot.util.talonfx.sim.TalonFXSimulation;

import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.DCMotorSim;

public class SpindexerIOSim extends SpindexerIOBase {
    private SystemSim<DCMotorSim> motorSim;
    private TalonFXSimulation leaderMotor;
    private TalonFXSimulation followerMotor;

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
        SpindexerMotorConfig.SPINDEXER_MOTOR_CONFIG.configure(leader);

        TalonFXSimulation follower =
                new TalonFXSimulation(
                        SpindexerDeviceIds.MOTOR_FOLLOW, SpindexerSettings.GEAR_RATIO, motorSim);
        SpindexerMotorConfig.SPINDEXER_MOTOR_CONFIG.configure(follower);
        follower.linkToReference(leader);

        super(leader, follower);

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
