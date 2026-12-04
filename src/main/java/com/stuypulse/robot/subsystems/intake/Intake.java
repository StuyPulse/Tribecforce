package com.stuypulse.robot.subsystems.intake;

import com.stuypulse.robot.constants.GlobalSettings;
import com.stuypulse.robot.subsystems.intake.IntakeIO.IntakeIOInputs;
import com.stuypulse.robot.subsystems.intake.IntakeIO.IntakeIOOutputs;
import com.stuypulse.robot.subsystems.intake.IntakeIO.PivotIOOutputMode;
import com.stuypulse.robot.subsystems.intake.IntakeIO.RollerIOOutputMode;
import com.stuypulse.robot.util.PeriodicSubsystem;

import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Voltage;

public class Intake extends PeriodicSubsystem {
    private final IntakeIO io;
    private final IntakeIOInputsAutoLogged inputs;
    private final IntakeIOOutputs outputs;

    @AutoLogOutput
    private PivotState pivotState;
    @AutoLogOutput 
    private RollerState rollerState;


    public enum PivotState {
        DEPLOY,
        STOW,
        DIGEST,
        HOME
    }

    public enum RollerState {
        FORWARD,
        REVERSE,
        STOP
    }

    public Intake(IntakeIO io) {
        this.io = io;
        inputs = new IntakeIOInputsAutoLogged();
        outputs = new IntakeIOOutputs();


        pivotState = PivotState.STOW;
        rollerState = RollerState.STOP;
    }

    private void runPivotPosition(Angle position) {
        outputs.pivotMode = PivotIOOutputMode.POSITION;
        outputs.pivotTargetPosition = position;
    }

    private void runPivotVoltage(Voltage voltage) {
        outputs.pivotMode = PivotIOOutputMode.VOLTAGE;
        outputs.pivotTargetVoltage = voltage;
    }

    private void runPivotTorqueCurrent(Current current) {
        outputs.pivotMode = PivotIOOutputMode.TORQUE_CURRENT;
        outputs.pivotTargetCurrent = current;
    }

    private void runRollersDutyCycle(double output) {
        outputs.rollerMode = RollerIOOutputMode.DUTY_CYCLE;
        outputs.rollerTargetDutyCycle = output;
    }

    private void stopRollers() {
        outputs.rollerMode = RollerIOOutputMode.STOP;
    }

    private void stopPivot() {
        outputs.pivotMode = PivotIOOutputMode.STOP;
    }

    @Override 
    public void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs("Intake", inputs);

        if (!GlobalSettings.EnabledSubsystems.INTAKE.get()) {
            stopPivot();
            stopRollers();
            return;
        }

    }
}
