// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.ElevatorConstants;
import frc.robot.Constants.RobotConstants;
import frc.robot.util.LoggedDynamicMotionMagicVoltage;
import frc.robot.util.LoggedTalonFXZeroer;
import frc.robot.util.LoggedTalonFX;
import frc.robot.util.LoggedTalonFX.TalonFXLogType;

public class ElevatorSubsystem extends SubsystemBase {
    public final String logName = "Elevator";

    public enum ElevatorState {
        STORE,
        ALGAE_STORE,
        CORAL_WAIT,
        CORAL_INTAKE,
        ALGAE_WAIT,
        ALGAE_INTAKE,
        L1,
        L2,
        L3,
        L4,
        ALGAE,
        
        HOLD,
        INIT,
        ZEROING,
        SAFE,
        MANUAL
    }

    private ElevatorState state = ElevatorState.HOLD;

    private LoggedTalonFX motorFront = new LoggedTalonFX(ElevatorConstants.DeviceIDs.motorFront, RobotConstants.CANBUS_MAIN);
    private LoggedTalonFX motorBackFollow = new LoggedTalonFX(ElevatorConstants.DeviceIDs.motorBack, RobotConstants.CANBUS_MAIN);

    private TalonFXConfiguration motorConfig = new TalonFXConfiguration();

    private LoggedDynamicMotionMagicVoltage requestPos = new LoggedDynamicMotionMagicVoltage(
        RobotConstants.LOG_TUNE + "/" + logName, RobotConstants.LOG_ROOT + "/" + logName, RobotConstants.ENABLE_FOC, ElevatorConstants.Controls.posStore,
        400.0, 900.0, 0, 0.3, 0.0, 15.0, 0.0, 0.1, 0.476
    );
    private boolean requestInitDone = false;
    private LoggedTalonFXZeroer requestInit = new LoggedTalonFXZeroer(
        RobotConstants.LOG_TUNE + "/" + logName + "/Init", RobotConstants.LOG_ROOT + "/" + logName + "/Init", RobotConstants.ENABLE_FOC, ElevatorConstants.Controls.voltsInit,
        ElevatorConstants.Controls.timeInit, ElevatorConstants.Controls.distInit
    );
    private LoggedTalonFXZeroer requestZero = new LoggedTalonFXZeroer(
        RobotConstants.LOG_TUNE + "/" + logName + "/Zero", RobotConstants.LOG_ROOT + "/" + logName + "/Zero", RobotConstants.ENABLE_FOC, -ElevatorConstants.Controls.voltsZeroing,
        ElevatorConstants.Controls.timeZeroing, ElevatorConstants.Controls.distZeroing
    );

    private LoggedNetworkNumber logManualPos = new LoggedNetworkNumber(
        RobotConstants.LOG_TUNE + "/" + logName + "/Manual Set Pos", 0.0
    );
    private boolean logConfigWasCoast = false;
    private LoggedNetworkBoolean logConfigCoast = new LoggedNetworkBoolean(
        RobotConstants.LOG_TUNE + "/" + logName + "/Coast Config", false
    );

    private ElevatorSubsystem() {
        configureMotors();
        configureEncoders();
    }
    private void configureMotors() {
        motorConfig.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
        motorConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        motorConfig.CurrentLimits.StatorCurrentLimitEnable = true;
        motorConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
        motorConfig.CurrentLimits.StatorCurrentLimit = 60;
        motorConfig.CurrentLimits.SupplyCurrentLimit = 60;
        motorConfig.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
        motorConfig.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
        motorConfig.SoftwareLimitSwitch.ForwardSoftLimitThreshold = ElevatorConstants.Encoders.motorLimitForward;
        motorConfig.SoftwareLimitSwitch.ReverseSoftLimitThreshold = ElevatorConstants.Encoders.motorLimitReverse;
        motorConfig.Feedback.SensorToMechanismRatio = ElevatorConstants.Encoders.motorSensorToMechanism;
        requestPos.applyConfigAndInit(
            motorConfig, GravityTypeValue.Elevator_Static,
            motorFront, motorBackFollow
        );
        requestPos.setFollower(MotorAlignmentValue.Opposed);
        motorFront.initLogging(
            RobotConstants.LOG_TUNE + "/" + logName, RobotConstants.LOG_ROOT + "/" + logName,
            TalonFXLogType.MECHANISM_POSITION, false
        );
    }
    private void configureEncoders() {
    }

    @Override
    public void periodic() {
        applyState();
        publishLogs();
    }
    private void applyState() {
        switch (state) {
            case STORE:
                requestPos.setPos(ElevatorConstants.Controls.posStore);
                break;
            case ALGAE_STORE:
                requestPos.setPos(ElevatorConstants.Controls.posAlgaeStore);
                break;
            case CORAL_WAIT:
                requestPos.setPos(ElevatorConstants.Controls.posCoralWait);
                break;
            case CORAL_INTAKE:
                requestPos.setPos(ElevatorConstants.Controls.posCoralIntake);
                break;
            case ALGAE_WAIT:
                requestPos.setPos(ElevatorConstants.Controls.posAlgaeWait);
                break;
            case ALGAE_INTAKE:
                requestPos.setPos(ElevatorConstants.Controls.posAlgaeIntake);
                break;
            case L1:
                requestPos.setPos(ElevatorConstants.Controls.posL1);
                break;
            case L2:
                requestPos.setPos(ElevatorConstants.Controls.posL2);
                break;
            case L3:
                requestPos.setPos(ElevatorConstants.Controls.posL3);
                break;
            case L4:
                requestPos.setPos(ElevatorConstants.Controls.posL4);
                break;
            case ALGAE:
                requestPos.setPos(ElevatorConstants.Controls.posAlgae);
                break;

            case HOLD:
                motorFront.stopMotor();
                break;
            case INIT:
                if (!requestInitDone) {
                    if (!requestInit.getZeroing()) requestInit.setZeroing(motorFront);
                    if (requestInit.updateZeroing()) requestInitDone = true;
                }
                break;
            case ZEROING:
                if (!requestZero.getZeroing()) requestZero.setZeroing(motorFront);
                if (requestZero.updateZeroing()) {
                    motorFront.setPosition(0.0);
                    motorBackFollow.setPosition(0.0);
                    state = ElevatorState.STORE;
                }
                break;
            case SAFE:
                requestPos.setPos(ElevatorConstants.Extras.posArmSafe);
                break;
            case MANUAL:
                requestPos.setPos(logManualPos.get());
                break;
        }

        boolean configCoast = logConfigCoast.get();
        if (configCoast && !logConfigWasCoast) {
            motorConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;
            requestPos.applyConfig();
        } else if (!configCoast && logConfigWasCoast) {
            motorConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
            requestPos.applyConfig();
        }
        logConfigWasCoast = configCoast;
    }
    private void publishLogs() {
        Logger.recordOutput(RobotConstants.LOG_ROOT + "/" + logName + "/State", state);
        requestPos.publishLogs();
        requestInit.publishLogs();
        requestZero.publishLogs();
        motorFront.publishLogs();

        Logger.recordOutput(RobotConstants.LOG_ROOT + "/" + logName + "/Init/State Done", requestInitDone);
    }

    public boolean isZeroed() {
        return requestZero.getZeroed();
    }
    public boolean isSafe() {
        if (requestInitDone) return true;
        else if (!isZeroed()) return false;
        double pos = motorFront.getPosition().getValueAsDouble();
        return pos >= ElevatorConstants.Extras.posArmSafe;
    }
    public boolean isAtSetpoint() {
        if (state == ElevatorState.HOLD) return true;
        else if (state == ElevatorState.INIT) return requestInitDone;
        else if (state == ElevatorState.ZEROING) return false;
        else return Math.abs(motorFront.getPosition().getValueAsDouble() - requestPos.getSetpoint()) <= ElevatorConstants.Extras.distSetpointCheck;
    }

    public ElevatorState getState() {
        return state;
    }
    public void setState(ElevatorState newState) {
        state = newState;
        if (state != ElevatorState.INIT && state != ElevatorState.HOLD) requestInitDone = false;
    }
    public Command setStateCmd(ElevatorState newState) {
        return new InstantCommand(() -> setState(newState));
    }

    private static ElevatorSubsystem INSTANCE;
    public static ElevatorSubsystem getInstance() {
        if (INSTANCE == null) INSTANCE = new ElevatorSubsystem();
        return INSTANCE;
    }
}
