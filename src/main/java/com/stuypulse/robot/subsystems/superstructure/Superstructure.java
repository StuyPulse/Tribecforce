/************************ PROJECT ZIXI ************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved.*/
/* This work is licensed under the terms of the MIT license.  */
/**************************************************************/
package com.stuypulse.robot.subsystems.superstructure;

import com.stuypulse.robot.subsystems.superstructure.hood.Hood;
import com.stuypulse.robot.subsystems.superstructure.shooter.Shooter;
import com.stuypulse.robot.subsystems.superstructure.turret.Turret;

import org.wpilib.command3.Command;
import org.wpilib.command3.StateMachine;
import org.wpilib.command3.StateMachine.State;

public class Superstructure {
    private final Turret turret;
    private final Shooter shooter;
    private final Hood hood;
    private final StateMachine stateMachine;

    public Superstructure(Turret turret, Shooter shooter, Hood hood) {
        this.turret = turret;
        this.shooter = shooter;
        this.hood = hood;
        this.stateMachine = new StateMachine("SuperstructureOrchestrator");
        State idk = stateMachine.addState(Command.noRequirements(coroutine -> {}).named(""));
        stateMachine.setInitialState(idk);
        // TODO: add states
    }
}
