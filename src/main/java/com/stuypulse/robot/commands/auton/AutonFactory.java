/************************ PROJECT TRIBECBOT *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.commands.auton;

import com.stuypulse.robot.subsystems.swerve.Swerve;
import com.stuypulse.robot.subsystems.vision.Vision;

import bline.path.Path;

/** Class that stores all auton commands */
public class AutonFactory {
    /** Add robot subsystems into this constructor for easy access when making autons */
    private final Swerve swerve;

    private final Vision vision;

    public AutonFactory(Swerve swerve, Vision vision) {
        this.swerve = swerve;
        this.vision = vision;
    }

    public Auton doNothingAuton() {
        return new Auton() {};
    }

    public Auton sqStraights() {
        Path[] paths = {new Path("sq-straight0"), new Path("sq-straight1"), new Path("sq-straight2"), new Path("sq-straight3")};

        return new BLineAuton(
            paths,

            "Straight Square",

            swerve.getPathBuilder()
                .build(paths[0])
                .withPoseReset(),

            swerve.getPathBuilder()
                .build(paths[1]),

            swerve.getPathBuilder()
                .build(paths[2]),

            swerve.getPathBuilder()
                .build(paths[3]));
    }

    public Auton sqContinuous() {
        Path[] paths = {new Path("continuous-square")};

        return new BLineAuton(
                paths, "Continous Square", swerve.getPathBuilder().build(paths[0]).withPoseReset());
    }
  
    public Auton curvy() {
        Path[] paths = {new Path("curve")};

        return new BLineAuton(
                paths, "Curvy", swerve.getPathBuilder().build(paths[0]).withPoseReset());
    }
}
