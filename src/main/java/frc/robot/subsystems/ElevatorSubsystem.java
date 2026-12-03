// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.ElevatorConstants;
import frc.robot.Constants.RobotConstants;

public class ElevatorSubsystem extends SubsystemBase {
  public enum ElevatorPos {
    STORE,
    L1,
    L2,
    L3,
    L4,
    ALGAE
  }
  private ElevatorPos currentState = ElevatorPos.STORE;

  private TalonFX motorFront = new TalonFX(ElevatorConstants.DeviceIDs.motorFront, RobotConstants.MAIN_SYSTEMS_CANBUS);
  private TalonFX motorBackFollow = new TalonFX(ElevatorConstants.DeviceIDs.motorBack, RobotConstants.MAIN_SYSTEMS_CANBUS);

  private TalonFXConfiguration motorConfig = new TalonFXConfiguration();

  private ElevatorSubsystem() {
    configureMotors();
  }
  private void configureMotors() {
    motorConfig.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
    motorConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    motorFront.getConfigurator().apply(motorConfig);
    motorBackFollow.getConfigurator().apply(motorConfig);
    motorBackFollow.setControl(new Follower(motorFront.getDeviceID(), MotorAlignmentValue.Opposed));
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
      case L1:
        break;
      case L2:
        break;
      case L3:
        break;
      case L4:
        break;
      case ALGAE:
        break;
    }
  }
  private void publishLogs() { // TODO
  }

  private static ElevatorSubsystem INSTANCE;
  public static ElevatorSubsystem getInstance() {
    if (INSTANCE == null) INSTANCE = new ElevatorSubsystem();
    return INSTANCE;
  }
}
