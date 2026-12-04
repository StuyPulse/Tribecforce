package com.stuypulse.robot.subsystems.intake;

import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.TorqueCurrentFOC;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.stuypulse.robot.util.talonfx.logged.LoggedTalonFX;

public abstract class IntakeIOBase implements IntakeIO {
    private final LoggedTalonFX pivotMotor;
    private final LoggedTalonFX leftRollerMotor;
    private final LoggedTalonFX rightRollerMotor;

    private final PositionVoltage pivotPositionController;
    private final TorqueCurrentFOC pivotTorqueCurrentController;
    private final Follower follower;
    private final VoltageOut pivotVoltageController;
    private final DutyCycleOut rollerController;

    protected IntakeIOBase(LoggedTalonFX pivotMotor, LoggedTalonFX leftRollerMotor, LoggedTalonFX rightRollerMotor) {
        this.pivotMotor = pivotMotor;
        this.leftRollerMotor = leftRollerMotor;
        this.rightRollerMotor = rightRollerMotor;

        pivotPositionController = new PositionVoltage(0);
        pivotTorqueCurrentController = new TorqueCurrentFOC(0);
        follower = new Follower(leftRollerMotor.getDeviceID(), MotorAlignmentValue.Opposed);
        pivotVoltageController = new VoltageOut(0);
        rollerController = new DutyCycleOut(0);

        this.rightRollerMotor.setControl(follower);
    } 

    public void updateInputs(IntakeIOInputs inputs) {
        pivotMotor.updateInputs(inputs.pivotInputs);
        leftRollerMotor.updateInputs(inputs.leftMotorInputs);
        rightRollerMotor.updateInputs(inputs.rightMotorInputs);
    }

    public void applyOutputs(IntakeIOOutputs outputs) {
        switch (outputs.pivotMode) {
            case POSITION -> pivotMotor.setControl(pivotPositionController.withPosition(outputs.pivotTargetPosition));

            case VOLTAGE -> pivotMotor.setControl(pivotVoltageController.withOutput(outputs.pivotTargetVoltage)); 

            case TORQUE_CURRENT -> pivotMotor.setControl(pivotTorqueCurrentController.withOutput(outputs.pivotTargetCurrent));

            case STOP -> pivotMotor.stopMotor();
        }

        switch (outputs.rollerMode) {
            case DUTY_CYCLE -> leftRollerMotor.setControl(rollerController.withOutput(outputs.rollerTargetDutyCycle));

            case STOP -> leftRollerMotor.stopMotor();
        }
    }
}
