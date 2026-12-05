// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.ctre.phoenix6.controls.DynamicMotionMagicVoltage;
import com.ctre.phoenix6.hardware.TalonFX;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.DynamicMotionMagicVoltage;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import java.util.function.DoubleSupplier;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class ElevatorSubsystem extends SubsystemBase {

  private static ElevatorSubsystem instance = null;

  // TODO: These should be constants, in a seperate constants file specifically for elevator
  private int LEADER_ID = 10;
  private int FOLLOWER_ID = 11;

  // ---- Dynamic Motion Magic profile (motor rotations) ----

  private static final double velocity = 38.0; // cruise velocity, motor rot/sec
  private static final double acceleration = 140.0; // acceleration, motor rot/sec^2s
  private static final double jerk = 140.0; // acceleration, motor rot/sec^2s
  
  // TODO: Set up constants with actual CAN_BUS
  private final TalonFX leader_motor = new TalonFX(LEADER_ID, "nullMaxwell");
  private final TalonFX follower_motor = new TalonFX(FOLLOWER_ID, "nullMaxenotwell");

  TalonFXConfiguration talonFXConfigs = new TalonFXConfiguration();


  private final DynamicMotionMagicVoltage request = new DynamicMotionMagicVoltage(0.0, velocity, acceleration);


  // TODO: Use logged network tables!! That way you can tune PID values much easier, look at old code from rebuilt or rebuiltoffseason for reference
  // ---- Slot 0 gains (volts, per motor rotation) ----
  private static final double KG = 0.25; // volts to hold the 13 lb carriage
  private static final double KS = 0.15; // volts to overcome friction
  private static final double KV = 0.12; // volts per motor rot/sec
  private static final double KA = 0.002; // volts per motor rot/sec^2
  private static final double KP = 2.2; // volts per motor rotation of error
  private static final double KI = 0.0; 
  private static final double KD = 0.02;

  ///motion magic configs
  
  ///other variables
  double targetPoint = 0.0;
  
  

  // 1. Set Slot 0 PID and Feedforward gains
  /** Creates a new ElevatorSubsystem. */
  public ElevatorSubsystem() {
    Slot0Configs Slot0Configs = talonFXConfigs.Slot0;

    //config setup

    Slot0Configs.kG = KG;  // Gravity feedforward (V) - useful for elevators/arms
    Slot0Configs.kS = KS; // Static friction feedforward (V)
    Slot0Configs.kV = KV; // Velocity feedforward (V / rps)
    Slot0Configs.kA = KA; // Acceleration feedforward (V / (rps/s))
    
    Slot0Configs.kP = KP;  // Proportional gain (V / rotation error)
    Slot0Configs.kI = KI;  // Integral gain
    Slot0Configs.kD = KD;  // Derivative gain (V / rps error)


    var motionMagicConfigs = talonFXConfigs.MotionMagic;
    motionMagicConfigs.MotionMagicCruiseVelocity = acceleration; // Target cruise velocity of 80 rps
    motionMagicConfigs.MotionMagicAcceleration = acceleration; // Target acceleration of 160 rps/s (0.5 seconds)
    motionMagicConfigs.MotionMagicJerk = jerk; // Target jerk of 1600 rps/s/s (0.1 seconds)

    leader_motor.getConfigurator().apply(talonFXConfigs); // Apply the configuration to the leader motor

    follower_motor.getConfigurator().apply(talonFXConfigs); // Apply the configuration to the follower motor

    follower_motor.setControl(new Follower(leader_motor.getDeviceID(), MotorAlignmentValue.Opposed));


  }

  // TODO: Removed all the example stuff highk unneeded
  /**
   * Example command factory method.
   *
   * @return a command
   */
  public Command exampleMethodCommand() {
    // Inline construction of command goes here.
    // Subsystem::RunOnce implicitly requires `this` subsystem.
    return runOnce(
        () -> {
          /* one-time action goes here */

          
        });
  }

  /**
   * An example method querying a boolean state of the subsystem (for example, a digital sensor).
   *
   * @return value of some boolean subsystem state, such as a digital sensor.
   */
  public boolean exampleCondition() {
    // Query some boolean state, such as a digital sensor.
    return false;
  }

  // TODO: This works for now (purely just for PID testing), but create a state machine for it with Enums for the long run
  public void setTargetPoint(double target) {
    targetPoint = target;

    leader_motor.setControl(request.withPosition(targetPoint));
  }


  public static ElevatorSubsystem getInstance() {
    if (instance == null) {
      instance = new ElevatorSubsystem();
    }
    return instance;
  }

  // TODO: Add logs because how will you check if position is good if you don't know position and setpoint
  @Override
  public void periodic() {
    // This method will be called once per scheduler run
    
    
  }

  @Override
  public void simulationPeriodic() {
    // This method will be called once per scheduler run during simulation
  }
}
