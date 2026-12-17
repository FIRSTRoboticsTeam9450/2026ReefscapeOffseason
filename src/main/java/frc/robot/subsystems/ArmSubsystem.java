// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.ArmConstants;
import frc.robot.Constants.RobotConstants;
import frc.robot.util.LoggedCANcoder;
import frc.robot.util.LoggedDynamicMotionMagicVoltage;
import frc.robot.util.LoggedTalonFX;
import frc.robot.util.LoggedVoltageOut;
import frc.robot.util.LoggedTalonFX.TalonFXLogType;

public class ArmSubsystem extends SubsystemBase {
    public final String logName = "Arm";

    public enum ArmArmState {
        STORE,
        CORAL_WAIT,
        CORAL_INTAKE,
        ALGAE_WAIT,
        ALGAE_INTAKE,
        CORAL_READY,
        CORAL_SCORE,
        ALGAE_READY,
        ALGAE_SCORE,
        
        HOLD,
        MANUAL
    }
    public enum ArmEndState {
        HOLD,
        INTAKE,
        OUTTAKE
    }
    
    private ArmArmState stateArm = ArmArmState.HOLD;
    private ArmEndState stateEnd = ArmEndState.HOLD;

    private LoggedTalonFX motorArm = new LoggedTalonFX(ArmConstants.DeviceIDs.motorArm, RobotConstants.CANBUS_MAIN);
    private LoggedTalonFX motorEnd = new LoggedTalonFX(ArmConstants.DeviceIDs.motorEnd, RobotConstants.CANBUS_MAIN);
    private LoggedCANcoder encoderArm = new LoggedCANcoder(ArmConstants.DeviceIDs.encoderArm, RobotConstants.CANBUS_MAIN);

    private TalonFXConfiguration motorArmConfig = new TalonFXConfiguration();
    private TalonFXConfiguration motorEndConfig = new TalonFXConfiguration();
    private CANcoderConfiguration encoderConfig = new CANcoderConfiguration();
    
    private LoggedDynamicMotionMagicVoltage requestPosArm = new LoggedDynamicMotionMagicVoltage(
        RobotConstants.LOG_TUNE + "/" + logName + "/Arm", RobotConstants.LOG_ROOT + "/" + logName + "/Arm", RobotConstants.ENABLE_FOC, ArmConstants.Controls.posStore,
        9.0, 7.0, 0.0, 0.3, 0.0, 30.0, 0.0, 0.07, 0.3
    );
    private LoggedVoltageOut requestVoltsEnd = new LoggedVoltageOut(
        RobotConstants.LOG_TUNE + "/" + logName + "/End", RobotConstants.LOG_ROOT + "/" + logName + "/End", RobotConstants.ENABLE_FOC, ArmConstants.Controls.voltsHold
    );

    private LoggedNetworkNumber logManualPosArm = new LoggedNetworkNumber(
        RobotConstants.LOG_TUNE + "/" + logName + "/Arm/Manual Set Pos", 0.0
    );
    private boolean logConfigWasCoast = false;
    private LoggedNetworkBoolean logConfigCoast = new LoggedNetworkBoolean(
        RobotConstants.LOG_TUNE + "/" + logName + "/Arm/Coast Config", false
    );

    private ArmSubsystem() {
        configureMotors();
        configureEncoders();
    }
    private void configureMotors() {
        motorArmConfig.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
        motorArmConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        motorArmConfig.CurrentLimits.StatorCurrentLimitEnable = true;
        motorArmConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
        motorArmConfig.CurrentLimits.StatorCurrentLimit = 60;
        motorArmConfig.CurrentLimits.SupplyCurrentLimit = 60;
        motorArmConfig.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.RemoteCANcoder;
        motorArmConfig.Feedback.FeedbackRemoteSensorID = ArmConstants.DeviceIDs.encoderArm;
        motorArmConfig.Feedback.RotorToSensorRatio = ArmConstants.Encoders.motorArmRotorToSensor;
        motorArmConfig.Feedback.SensorToMechanismRatio = ArmConstants.Encoders.motorArmSensorToMechanism;
        requestPosArm.applyConfigAndInit(
            motorArmConfig, GravityTypeValue.Arm_Cosine,
            motorArm
        );
        motorArm.initLogging(
            RobotConstants.LOG_TUNE + "/" + logName + "/Arm", RobotConstants.LOG_ROOT + "/" + logName + "/Arm",
            TalonFXLogType.MECHANISM_POSITION, false
        );

        motorEndConfig.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
        motorEndConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;
        motorEndConfig.CurrentLimits.StatorCurrentLimitEnable = true;
        motorEndConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
        motorEndConfig.CurrentLimits.StatorCurrentLimit = 60;
        motorEndConfig.CurrentLimits.SupplyCurrentLimit = 60;
        requestVoltsEnd.applyConfigAndInit(
            motorEndConfig,
            motorEnd
        );
        motorEnd.initLogging(
            RobotConstants.LOG_TUNE + "/" + logName + "/End", RobotConstants.LOG_ROOT + "/" + logName + "/End",
            TalonFXLogType.FLYWHEEL_VELOCITY, false
        );
    }
    private void configureEncoders() {
        encoderConfig.MagnetSensor.AbsoluteSensorDiscontinuityPoint = ArmConstants.Encoders.encoderArmDiscontinuityPoint;
        encoderConfig.MagnetSensor.MagnetOffset = ArmConstants.Encoders.encoderArmMagnetOffset;
        encoderConfig.MagnetSensor.SensorDirection = SensorDirectionValue.CounterClockwise_Positive;
        encoderArm.getConfigurator().apply(encoderConfig);
        encoderArm.initLogging(
            RobotConstants.LOG_TUNE + "/" + logName + "/Arm Encoder", RobotConstants.LOG_ROOT + "/" + logName + "/Arm Encoder"
        );
    }

    @Override
    public void periodic() {
        applyState();
        publishLogs();
    }
    private void applyState() {
        switch (stateArm) {
            case STORE:
                requestPosArm.setPos(ArmConstants.Controls.posStore);
                break;
            case CORAL_WAIT:
                requestPosArm.setPos(ArmConstants.Controls.posCoralWait);
                break;
            case CORAL_INTAKE:
                requestPosArm.setPos(ArmConstants.Controls.posCoralIntake);
                break;
            case ALGAE_WAIT:
                requestPosArm.setPos(ArmConstants.Controls.posAlgaeWait);
                break;
            case ALGAE_INTAKE:
                requestPosArm.setPos(ArmConstants.Controls.posAlgaeIntake);
                break;
            case CORAL_READY:
                requestPosArm.setPos(ArmConstants.Controls.posCoralReady);
                break;
            case CORAL_SCORE:
                requestPosArm.setPos(ArmConstants.Controls.posCoralScore);
                break;
            case ALGAE_READY:
                requestPosArm.setPos(ArmConstants.Controls.posAlgaeReady);
                break;
            case ALGAE_SCORE:
                requestPosArm.setPos(ArmConstants.Controls.posAlgaeScore);
                break;

            case HOLD:
                motorArm.stopMotor();
                break;
            case MANUAL:
                requestPosArm.setPos(logManualPosArm.get());
                break;
        }
        switch (stateEnd) {
            case HOLD:
                requestVoltsEnd.setVolts(ArmConstants.Controls.voltsHold);
                break;
            case INTAKE:
                requestVoltsEnd.setVolts(ArmConstants.Controls.voltsIntake);
                break;
            case OUTTAKE:
                requestVoltsEnd.setVolts(-ArmConstants.Controls.voltsOuttake);
                break;
        }
        
        boolean configCoast = logConfigCoast.get();
        if (configCoast && !logConfigWasCoast) {
            motorArmConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;
            requestPosArm.applyConfig();
        } else if (!configCoast && logConfigWasCoast) {
            motorArmConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
            requestPosArm.applyConfig();
        }
        logConfigWasCoast = configCoast;
    }
    private void publishLogs() {
        Logger.recordOutput(RobotConstants.LOG_ROOT + "/" + logName + "/Arm State", stateArm);
        Logger.recordOutput(RobotConstants.LOG_ROOT + "/" + logName + "/End State", stateEnd);
        requestPosArm.publishLogs();
        requestVoltsEnd.publishLogs();
        motorArm.publishLogs();
        motorEnd.publishLogs();
        encoderArm.publishLogs();
    }

    public boolean isSafeArm() {
        double pos = motorArm.getPosition().getValueAsDouble();
        if (pos < 0.0 || pos > 1.0) return false;
        return pos <= ArmConstants.Extras.posMinSafe || 1 - pos <= ArmConstants.Extras.posMinSafe;
    }
    public boolean isAtSetpointArm() {
        if (stateArm == ArmArmState.HOLD) return true;
        else return Math.abs(motorArm.getPosition().getValueAsDouble() - requestPosArm.getSetpoint()) <= ArmConstants.Extras.distSetpointCheck;
    }

    public ArmArmState getStateArm() {
        return stateArm;
    }
    public void setStateArm(ArmArmState newStateArm) {
        stateArm = newStateArm;
    }
    public Command setStateArmCmd(ArmArmState newStateArm) {
        return new InstantCommand(() -> setStateArm(newStateArm));
    }
    public ArmEndState getStateEnd() {
        return stateEnd;
    }
    public void setStateEnd(ArmEndState newStateEnd) {
        stateEnd = newStateEnd;
    }
    public Command setStateEndCmd(ArmEndState newStateEnd) {
        return new InstantCommand(() -> setStateEnd(newStateEnd));
    }

    private static ArmSubsystem INSTANCE;
    public static ArmSubsystem getInstance() {
        if (INSTANCE == null) INSTANCE = new ArmSubsystem();
        return INSTANCE;
    }
}
