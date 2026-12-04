package com.stuypulse.robot.subsystems.intake;

import org.wpilib.math.geometry.Rotation2d;

public interface IntakeConstants {
    interface IntakeSettings {
        Rotation2d PIVOT_STOW_ANGLE = Rotation2d.fromDegrees(71.0);
        Rotation2d PIVOT_DEPLOY_ANGLE = Rotation2d.fromDegrees(-10.0);
        Rotation2d PIVOT_DIGEST_ANGLE = Rotation2d.fromDegrees(30);

        Rotation2d ANGLE_THRESHOLD_FOR_HOLDING_VOLTAGE = Rotation2d.fromDegrees(20.0);

        double FORWARD_DUTY_CYCLE = 1;
        double REVERSE_DUTY_CYCLE = -1;
    }
}
