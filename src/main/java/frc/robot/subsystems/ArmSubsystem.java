// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.ArmConstants;
import frc.robot.Constants.RobotConstants;

public class ArmSubsystem extends SubsystemBase {
  public enum ArmState {
    STORE,
    CORAL_INTAKE,
    ALGAE_INTAKE,
    EXTEND,
  }
  private ArmState currentState = ArmState.STORE;

  private TalonFX motorArm = new TalonFX(ArmConstants.DeviceIDs.motorArm, RobotConstants.MAIN_SYSTEMS_CANBUS);
  private TalonFX motorEnd = new TalonFX(ArmConstants.DeviceIDs.motorEnd, RobotConstants.MAIN_SYSTEMS_CANBUS);
  private CANcoder encoderArm = new CANcoder(ArmConstants.DeviceIDs.encoderArm, RobotConstants.MAIN_SYSTEMS_CANBUS);

  private TalonFXConfiguration motorArmConfig = new TalonFXConfiguration();
  private TalonFXConfiguration motorEndConfig = new TalonFXConfiguration();
  private CANcoderConfiguration encoderConfig = new CANcoderConfiguration();

  private ArmSubsystem() {
    configureMotors();
    configureEncoders();
  }
  private void configureMotors() {
    motorArmConfig.MotorOutput.Inverted = InvertedValue.Clockwise_Positive; // TODO
    motorArmConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    motorArm.getConfigurator().apply(motorArmConfig);

    motorEndConfig.MotorOutput.Inverted = InvertedValue.Clockwise_Positive; // TODO
    motorEndConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;
    motorEnd.getConfigurator().apply(motorEndConfig);
  }
  private void configureEncoders() {
    encoderConfig.MagnetSensor.AbsoluteSensorDiscontinuityPoint = ArmConstants.Encoders.encoderArmDiscontinuityPoint;
    encoderConfig.MagnetSensor.MagnetOffset = ArmConstants.Encoders.encoderArmMagnetOffset;
    encoderConfig.MagnetSensor.SensorDirection = SensorDirectionValue.Clockwise_Positive; // TODO
    encoderArm.getConfigurator().apply(encoderConfig);
  }

  @Override
  public void periodic() {
    applyState();
    publishLogs();
  }
  private void applyState() { // TODO
    switch (currentState) {
      case STORE:
        break;
      case CORAL_INTAKE:
        break;
      case ALGAE_INTAKE:
        break;
      case EXTEND:
        break;
    }
  }
  private void publishLogs() { // TODO
  }

  private static ArmSubsystem INSTANCE;
  public static ArmSubsystem getInstance() {
    if (INSTANCE == null) INSTANCE = new ArmSubsystem();
    return INSTANCE;
  }
}
