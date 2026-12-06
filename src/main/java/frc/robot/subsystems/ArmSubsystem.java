// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import org.littletonrobotics.junction.Logger;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.ArmConstants;
import frc.robot.Constants.RobotConstants;
import frc.robot.util.LoggedCANcoder;
import frc.robot.util.LoggedMotionMagicVoltage;
import frc.robot.util.LoggedTalonFX;
import frc.robot.util.LoggedVoltageOut;
import frc.robot.util.LoggedTalonFX.TalonFXLogType;

public class ArmSubsystem extends SubsystemBase {
    public final String logName = "Arm";

    public enum ArmState {
        STORE,
        CORAL_INTAKE,
        ALGAE_INTAKE,
        EXTEND,
    }
    
    private ArmState currentState = ArmState.STORE;

    private LoggedTalonFX motorArm = new LoggedTalonFX(ArmConstants.DeviceIDs.motorArm, RobotConstants.MAIN_SYSTEMS_CANBUS);
    private LoggedTalonFX motorEnd = new LoggedTalonFX(ArmConstants.DeviceIDs.motorEnd, RobotConstants.MAIN_SYSTEMS_CANBUS);
    private LoggedCANcoder encoderArm = new LoggedCANcoder(ArmConstants.DeviceIDs.encoderArm, RobotConstants.MAIN_SYSTEMS_CANBUS);

    private TalonFXConfiguration motorArmConfig = new TalonFXConfiguration();
    private TalonFXConfiguration motorEndConfig = new TalonFXConfiguration();
    private CANcoderConfiguration encoderConfig = new CANcoderConfiguration();
    
    private LoggedMotionMagicVoltage requestPosArm = new LoggedMotionMagicVoltage(
        RobotConstants.TUNE_LOG_NAME + "/" + logName + "/Arm", RobotConstants.ROOT_LOG_NAME + "/" + logName + "/Arm", RobotConstants.ENABLE_FOC, ArmConstants.Controls.posStore,
        0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
    ); // TODO
    private LoggedVoltageOut requestVoltsEnd = new LoggedVoltageOut(
        RobotConstants.TUNE_LOG_NAME + "/" + logName + "/End", RobotConstants.ROOT_LOG_NAME + "/" + logName + "/End", RobotConstants.ENABLE_FOC, ArmConstants.Controls.voltsStore
    );

    private ArmSubsystem() {
        configureMotors();
        configureEncoders();
    }
    private void configureMotors() {
        motorArmConfig.MotorOutput.Inverted = InvertedValue.Clockwise_Positive; // TODO
        motorArmConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        // motorArmConfig.CurrentLimits; // TODO
        requestPosArm.applyConfigAndInit(
            motorArmConfig, GravityTypeValue.Arm_Cosine,
            motorArm
        );
        motorArm.initLogging(
            RobotConstants.TUNE_LOG_NAME + "/" + logName + "/Arm", RobotConstants.ROOT_LOG_NAME + "/" + logName + "/Arm",
            TalonFXLogType.MECHANISM_POSITION, false
        );

        motorEndConfig.MotorOutput.Inverted = InvertedValue.Clockwise_Positive; // TODO
        motorEndConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;
        // motorEndConfig.CurrentLimits; // TODO
        requestVoltsEnd.applyConfigAndInit(
            motorEndConfig,
            motorEnd
        );
        motorEnd.initLogging(
            RobotConstants.TUNE_LOG_NAME + "/" + logName + "/End", RobotConstants.ROOT_LOG_NAME + "/" + logName + "/End",
            TalonFXLogType.FLYWHEEL_VELOCITY, false
        );
    }
    private void configureEncoders() {
        encoderConfig.MagnetSensor.AbsoluteSensorDiscontinuityPoint = ArmConstants.Encoders.encoderArmDiscontinuityPoint;
        encoderConfig.MagnetSensor.MagnetOffset = ArmConstants.Encoders.encoderArmMagnetOffset;
        encoderConfig.MagnetSensor.SensorDirection = SensorDirectionValue.CounterClockwise_Positive; // TODO
        encoderArm.getConfigurator().apply(encoderConfig);
        encoderArm.initLogging(
            RobotConstants.TUNE_LOG_NAME + "/" + logName + "/Arm Enc", RobotConstants.ROOT_LOG_NAME + "/" + logName + "/Arm Enc"
        );
    }

    @Override
    public void periodic() {
        applyState();
        publishLogs();
    }
    private void applyState() {
        switch (currentState) {
            case STORE:
                requestPosArm.setPos(ArmConstants.Controls.posStore);
                requestVoltsEnd.setVolts(ArmConstants.Controls.voltsStore);
                break;
            case CORAL_INTAKE:
                requestPosArm.setPos(ArmConstants.Controls.posCoralIntake);
                requestVoltsEnd.setVolts(ArmConstants.Controls.voltsCoralIntake);
                break;
            case ALGAE_INTAKE:
                requestPosArm.setPos(ArmConstants.Controls.posAlgaeIntake);
                requestVoltsEnd.setVolts(ArmConstants.Controls.voltsAlgaeIntake);
                break;
            case EXTEND:
                requestPosArm.setPos(ArmConstants.Controls.posExtend);
                requestVoltsEnd.setVolts(ArmConstants.Controls.voltsExtend);
                break;
        }
    }
    private void publishLogs() {
        Logger.recordOutput(RobotConstants.ROOT_LOG_NAME + "/" + logName + "/State", currentState);
        requestPosArm.publishLogs();
        requestVoltsEnd.publishLogs();
        motorArm.publishLogs();
        motorEnd.publishLogs();
        encoderArm.publishLogs();
    }

    private static ArmSubsystem INSTANCE;
    public static ArmSubsystem getInstance() {
        if (INSTANCE == null) INSTANCE = new ArmSubsystem();
        return INSTANCE;
    }
}
