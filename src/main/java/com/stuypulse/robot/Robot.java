/************************ PROJECT TRIBECBOT *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot;

import com.stuypulse.robot.commands.auton.AutonFactory;
import com.stuypulse.robot.commands.subsystems.DriveCommands;
import com.stuypulse.robot.constants.DriverConstants;
import com.stuypulse.robot.constants.FieldConstants;
import com.stuypulse.robot.constants.GlobalSettings;
import com.stuypulse.robot.generated.BuildConstants;
import com.stuypulse.robot.opmodes.AutonOpMode;
import com.stuypulse.robot.opmodes.sysid.SwerveDriveSysId;
import com.stuypulse.robot.subsystems.handoff.Handoff;
import com.stuypulse.robot.subsystems.handoff.Handoff.HandoffState;
import com.stuypulse.robot.subsystems.handoff.HandoffIO;
import com.stuypulse.robot.subsystems.handoff.HandoffIOReal;
import com.stuypulse.robot.subsystems.handoff.HandoffIOSim;
import com.stuypulse.robot.subsystems.intake.Intake;
import com.stuypulse.robot.subsystems.intake.IntakeIO;
import com.stuypulse.robot.subsystems.intake.IntakeIOReal;
import com.stuypulse.robot.subsystems.intake.IntakeIOSim;
import com.stuypulse.robot.subsystems.leds.LED;
import com.stuypulse.robot.subsystems.leds.LEDIO;
import com.stuypulse.robot.subsystems.leds.LEDIOReal;
import com.stuypulse.robot.subsystems.leds.LEDIOSim;
import com.stuypulse.robot.subsystems.spindexer.Spindexer;
import com.stuypulse.robot.subsystems.spindexer.Spindexer.SpindexerState;
import com.stuypulse.robot.subsystems.spindexer.SpindexerIO;
import com.stuypulse.robot.subsystems.spindexer.SpindexerIOReal;
import com.stuypulse.robot.subsystems.spindexer.SpindexerIOSim;
import com.stuypulse.robot.subsystems.superstructure.Superstructure;
import com.stuypulse.robot.subsystems.superstructure.Superstructure.SuperstructureState;
import com.stuypulse.robot.subsystems.superstructure.hood.Hood;
import com.stuypulse.robot.subsystems.superstructure.hood.HoodIO;
import com.stuypulse.robot.subsystems.superstructure.hood.HoodIOReal;
import com.stuypulse.robot.subsystems.superstructure.shooter.Shooter;
import com.stuypulse.robot.subsystems.superstructure.shooter.ShooterIO;
import com.stuypulse.robot.subsystems.superstructure.shooter.ShooterIOReal;
import com.stuypulse.robot.subsystems.superstructure.shooter.ShooterIOSim;
import com.stuypulse.robot.subsystems.superstructure.turret.Turret;
import com.stuypulse.robot.subsystems.superstructure.turret.TurretIO;
import com.stuypulse.robot.subsystems.superstructure.turret.TurretIOReal;
import com.stuypulse.robot.subsystems.superstructure.turret.TurretIOSim;
import com.stuypulse.robot.subsystems.swerve.GyroIO;
import com.stuypulse.robot.subsystems.swerve.GyroIOPigeon2;
import com.stuypulse.robot.subsystems.swerve.ModuleIO;
import com.stuypulse.robot.subsystems.swerve.ModuleIOSim;
import com.stuypulse.robot.subsystems.swerve.ModuleIOTalonFX;
import com.stuypulse.robot.subsystems.swerve.Swerve;
import com.stuypulse.robot.subsystems.swerve.TunerConstants;
import com.stuypulse.robot.subsystems.vision.Vision;
import com.stuypulse.robot.subsystems.vision.VisionConstants;
import com.stuypulse.robot.subsystems.vision.VisionConstants.Camera;
import com.stuypulse.robot.subsystems.vision.VisionConstants.CameraType;
import com.stuypulse.robot.subsystems.vision.VisionIO;
import com.stuypulse.robot.subsystems.vision.VisionIOLimelight;
import com.stuypulse.robot.subsystems.vision.VisionIOPhoton;
import com.stuypulse.robot.util.PeriodicSubsystem;
import com.stuypulse.robot.util.robotsimulation.BatterySimulation;

import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.Trigger;
import org.wpilib.command3.button.CommandGamepad;
import org.wpilib.command3.sysid.SysIdRoutine;
import org.wpilib.command3.sysid.SysIdRoutine.Direction;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.tunable.Tunables;
import org.wpilib.util.Alert;

import java.util.EnumMap;
import java.util.Optional;
import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.LoggedOpModeRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;

/**
 * Robot Class
 *
 * <p>This is the main class for robot code, instantiated in {@link com.stuypulse.robot.Main} It
 * extends TimedRobot, meaning that the methods in this class are called automatically during
 * specific states of the robot.
 */
public class Robot extends LoggedOpModeRobot {
    private static final Alert allianceMissing =
            new Alert(
                    "MissingAllianceWarning",
                    "Alliance optional has no value present",
                    Alert.Level.MEDIUM);

    /**
     * Checks the alliance the robot is on
     *
     * @return true if the robot is on the blue alliance, false if the robot is on the red alliance,
     *     and false if alliance cannot be determined.
     */
    public static boolean isBlue() {
        final Optional<Alliance> alliance = MatchState.getAlliance();
        if (alliance.isPresent()) {
            allianceMissing.set(false);
            return alliance.get() == Alliance.BLUE;
        } else {
            allianceMissing.set(true);
        }
        return false;
    }

    // Gamepads
    public final CommandGamepad driver =
            new CommandGamepad(DriverConstants.Driver.DRIVER_INDEX); // model-agnostic

    // controller

    private boolean driverMoving() {
        return Math.abs(driver.getLeftX()) > DriverConstants.Driver.Drive.DEADBAND
                || Math.abs(driver.getLeftY()) > DriverConstants.Driver.Drive.DEADBAND
                || Math.abs(driver.getRightX()) > DriverConstants.Driver.Drive.DEADBAND;
    }

    public final Swerve swerve;
    public final Vision vision;
    public final Intake intake;
    public final Handoff handoff;
    public final Spindexer spindexer;
    public final Superstructure superstructure;
    public final LED leds;

    public final Scheduler defaultScheduler;

    public Robot() {
        this.defaultScheduler = Scheduler.getDefault();
        configureLogging();

        switch (GlobalSettings.CURRENT_MODE) {
            case REAL -> {
                swerve =
                        new Swerve(
                                new GyroIOPigeon2(),
                                new ModuleIOTalonFX(TunerConstants.FrontLeft),
                                new ModuleIOTalonFX(TunerConstants.FrontRight),
                                new ModuleIOTalonFX(TunerConstants.BackLeft),
                                new ModuleIOTalonFX(TunerConstants.BackRight));
                EnumMap<Camera, VisionIO> visionIOMap = new EnumMap<>(Camera.class);
                for (Camera camera : VisionConstants.Camera.values()) {
                    visionIOMap.put(
                            camera,
                            camera.getCameraType() == CameraType.LIMELIGHT
                                    ? new VisionIOLimelight(
                                            camera.getName(), camera.getRobotToCamera())
                                    : new VisionIOPhoton(
                                            camera.getName(), camera.getRobotToCamera()));
                }
                intake = new Intake(new IntakeIOReal());

                handoff = new Handoff(new HandoffIOReal());
                spindexer = new Spindexer(new SpindexerIOReal());

                superstructure =
                        new Superstructure(
                                new Hood(new HoodIOReal()),
                                new Shooter(new ShooterIOReal()),
                                new Turret(new TurretIOReal()),
                                swerve,
                                this::driverMoving);
                vision = new Vision(swerve.visionConsumer, visionIOMap, swerve::getRotation);
                leds =
                        new LED(
                                new LEDIOReal(),
                                () -> vision.isCameraDead(Camera.LEFT),
                                () -> vision.isCameraDead(Camera.RIGHT),
                                () -> vision.isCameraDead(Camera.BACK));
            }

            case SIM -> {
                swerve =
                        new Swerve(
                                new GyroIO() {},
                                new ModuleIOSim(TunerConstants.FrontLeft),
                                new ModuleIOSim(TunerConstants.FrontRight),
                                new ModuleIOSim(TunerConstants.BackLeft),
                                new ModuleIOSim(TunerConstants.BackRight));
                EnumMap<Camera, VisionIO> visionIOMap = new EnumMap<>(Camera.class);
                // for (Camera camera : Camera.values()) {
                //     visionIOMap.put(
                //             camera,
                //             new VisionIOPhotonSim(
                //                     camera.getName(), camera.getRobotToCamera(),
                // swerve::getPose));
                // }
                for (Camera camera : Camera.values()) {
                    visionIOMap.put(camera, new VisionIO() {});
                }
                intake = new Intake(new IntakeIOSim());

                handoff = new Handoff(new HandoffIOSim());
                spindexer = new Spindexer(new SpindexerIOSim());

                superstructure =
                        new Superstructure(
                                new Hood(new HoodIO() {}),
                                new Shooter(new ShooterIOSim()),
                                new Turret(new TurretIOSim()),
                                swerve,
                                this::driverMoving);
                vision = new Vision(swerve.visionConsumer, visionIOMap, swerve::getRotation);
                leds =
                        new LED(
                                new LEDIOSim(),
                                () -> vision.isCameraDead(Camera.LEFT),
                                () -> vision.isCameraDead(Camera.RIGHT),
                                () -> vision.isCameraDead(Camera.BACK));
            }

            default -> {
                swerve =
                        new Swerve(
                                new GyroIO() {},
                                new ModuleIO() {},
                                new ModuleIO() {},
                                new ModuleIO() {},
                                new ModuleIO() {});

                EnumMap<Camera, VisionIO> visionIOMap = new EnumMap<>(Camera.class);
                for (Camera camera : Camera.values()) {
                    visionIOMap.put(camera, new VisionIO() {});
                }
                intake = new Intake(new IntakeIO() {});

                handoff = new Handoff(new HandoffIO() {});
                spindexer = new Spindexer(new SpindexerIO() {});
                superstructure =
                        new Superstructure(
                                new Hood(new HoodIO() {}),
                                new Shooter(new ShooterIO() {}),
                                new Turret(new TurretIO() {}),
                                swerve,
                                this::driverMoving);
                vision = new Vision(swerve.visionConsumer, visionIOMap, swerve::getRotation);
                leds =
                        new LED(
                                new LEDIO() {},
                                () -> vision.isCameraDead(Camera.LEFT),
                                () -> vision.isCameraDead(Camera.RIGHT),
                                () -> vision.isCameraDead(Camera.BACK));
            }
        }

        configureDefaultCommands();
        configureButtonBindings();
        configureAutons();
        configureSysIds();
        publishOpModes();
    }

    /*********************/
    /*** CONFIGURATION ***/
    /*********************/

    private void configureLogging() {
        // Git metadata
        Logger.recordMetadata("ProjectName", BuildConstants.MAVEN_NAME);
        Logger.recordMetadata("BuildDate", BuildConstants.BUILD_DATE);
        Logger.recordMetadata("GitCommitMessage", BuildConstants.GIT_MESSAGE);
        if (!BuildConstants.GIT_LINK.isBlank()) {
            Logger.recordMetadata("GitCommitLink", BuildConstants.GIT_LINK);
        }
        Logger.recordMetadata(
                "GitPushStatus",
                switch (BuildConstants.GIT_PUSH_STATUS) {
                    case "PUSHED" -> "Commit pushed to remote repository";
                    case "NOT_PUSHED" -> "Local commit not pushed to remote repository";
                    case "STALE" -> "Could not verify push status. Cached information may be stale";
                    default -> "Unable to determine commit push status";
                });
        Logger.recordMetadata("GitSHA", BuildConstants.GIT_SHA);
        Logger.recordMetadata("GitDate", BuildConstants.GIT_DATE);
        Logger.recordMetadata("GitBranch", BuildConstants.GIT_BRANCH);
        Logger.recordMetadata(
                "GitDirty",
                switch (BuildConstants.DIRTY) {
                    case 0 -> "All changes committed";
                    case 1 -> "Uncommitted changes";
                    default -> "Unknown";
                });

        // Log setup
        switch (GlobalSettings.CURRENT_MODE) {
            case REAL -> {
                // Running on a real robot, log to a USB stick ("/U/logs")
                Logger.addDataReceiver(new WPILOGWriter("home/systemcore/logs"));
                Logger.addDataReceiver(new NT4Publisher());
            }

            case SIM -> {
                // Running a physics simulator, log to NT
                Logger.addDataReceiver(new NT4Publisher());
            }

            case REPLAY -> {
                // Replaying a log, set up replay source
                setUseTiming(false); // Run as fast as possible
                String logPath = LogFileUtil.findReplayLog();
                Logger.setReplaySource(new WPILOGReader(logPath));
                Logger.addDataReceiver(
                        new WPILOGWriter(LogFileUtil.addPathSuffix(logPath, "_replay")));
            }
        }

        Logger.start();
        Tunables.publish("Field", FieldConstants.FIELD_2D);
    }

    private void configureDefaultCommands() {
        swerve.setDefaultCommand(DriveCommands.joystickDrive(swerve, driver));

        new Trigger(superstructure::shouldStop)
                .whileTrue(
                        superstructure
                                .commandSuperstructureState(SuperstructureState.STOW)
                                .alongWith(
                                        spindexer.commandSpindexerState(SpindexerState.STOP),
                                        handoff.commandHandoffState(HandoffState.STOP))
                                .named("StopSuperstructure"));

        LoggedNetworkBoolean upperHardStop =
                new LoggedNetworkBoolean("/Tuning/Superstructure/Hood/SeedUpperHardStop", false);
        LoggedNetworkBoolean lowerHardStop =
                new LoggedNetworkBoolean("/Tuning/Superstructure/Hood/SeedLowerHardStop", false);
        new Trigger(upperHardStop).onTrue(superstructure.seedHoodAtUpperHardStop());
        new Trigger(lowerHardStop).onTrue(superstructure.seedHoodAtLowerHardStop());

        LoggedNetworkBoolean runSeedDeployed =
                new LoggedNetworkBoolean("Tuning/Intake/SeedDeployed", false);
        LoggedNetworkBoolean runSeedStowed =
                new LoggedNetworkBoolean("Tuning/Intake/SeedStowed", false);
        new Trigger(runSeedDeployed).onTrue(intake.seedDeployed());
        new Trigger(runSeedStowed).onTrue(intake.seedStowed());
        leds.setDefaultCommand(
                leds.defaultCommand(
                        superstructure::isUnderTrench,
                        superstructure::isTurretWrapping,
                        superstructure::getState,
                        vision::getMaxTagCount,
                        intake::getPivotState));
    }

    private void configureButtonBindings() {
        driver.dpadUp().onTrue(DriveCommands.resetHeading(swerve, Rotation2d.ZERO));

        driver.faceUp()
                .onTrue(
                        superstructure
                                .commandSuperstructureState(SuperstructureState.INTERPOLATION)
                                .andThen(
                                        Command.waitUntil(superstructure::readyToShoot)
                                                .named("WaitUntilSuperstructureReady")
                                                .andThen(
                                                        handoff.commandHandoffState(
                                                                HandoffState.FOWARD))
                                                .andThen(
                                                        spindexer.commandSpindexerState(
                                                                SpindexerState.FORWARD))
                                                .named("ShootInPlace"))
                                .named("temporary"))
                .onFalse(
                        handoff.commandHandoffState(HandoffState.STOP)
                                .alongWith(spindexer.commandSpindexerState(SpindexerState.STOP))
                                .named("StopShoot"));

        driver.leftTrigger().onTrue(intake.stow());
        driver.rightTrigger().onTrue(intake.deploy());

        driver.leftBumper().onTrue(intake.stopRollersDeployed());
        driver.rightBumper().onTrue(intake.outtake()).onFalse(intake.stopRollersSamePivot());
    }

    private void configureAutons() {
        AutonFactory autonFactory = new AutonFactory(swerve, vision);

        AutonOpMode.addDefaultAuton("Do Nothing", autonFactory.doNothingAuton());

        addOpMode(RobotMode.AUTONOMOUS, "Chooser Auton", () -> new AutonOpMode(this));
    }

    private void configureSysIds() {
        addOpMode(
                RobotMode.UTILITY,
                "Quasistatic Reverse",
                "SysId",
                () -> new SwerveDriveSysId(swerve, Direction.REVERSE, SysIdRoutine::quasistatic));
        addOpMode(
                RobotMode.UTILITY,
                "Quasistatic Forward",
                "SysId",
                () -> new SwerveDriveSysId(swerve, Direction.FORWARD, SysIdRoutine::quasistatic));
        addOpMode(
                RobotMode.UTILITY,
                "Dynamic Forward",
                "SysId",
                () -> new SwerveDriveSysId(swerve, Direction.FORWARD, SysIdRoutine::dynamic));
        addOpMode(
                RobotMode.UTILITY,
                "Dynamic Reverse",
                "SysId",
                () -> new SwerveDriveSysId(swerve, Direction.REVERSE, SysIdRoutine::dynamic));
    }

    /************************/
    /*** ROBOT SCHEDULING ***/
    /************************/

    @Override
    public void robotPeriodic() {
        defaultScheduler.run();
        PeriodicSubsystem.runAllPeriodicAfterScheduler();
    }

    @Override
    public void simulationPeriodic() {
        BatterySimulation.updateBatterySim();
    }
}
