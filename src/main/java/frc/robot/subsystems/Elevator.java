package frc.robot.subsystems;

import edu.wpi.first.units.measure.Acceleration;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import java.util.function.DoubleSupplier;

import javax.accessibility.AccessibleRelation;

import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.DynamicMotionMagicVoltage;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

import frc.robot.RobotConstants;

// TODO: General thoughts: Add a logger so you can tune, use logged network numbers so you don't have to change it all in code over and over again
// TODO: Add a way you can just go from close to max elevator height to 0 so that way you can PID tune
    // Question: Are you asking add a method to go from store to max to test
public class Elevator extends SubsystemBase {

    // Elevator states
    public enum Position {

        STORE(ElevatorConstants.STORE),
        L1(ElevatorConstants.LEVEL_1),
        L2(ElevatorConstants.LEVEL_2),
        L3(ElevatorConstants.LEVEL_3),
        L4(ElevatorConstants.LEVEL_4);

        public final double rotations;

        Position(double rotations) {
            this.rotations = rotations;
        }
    }

    private static Elevator instance;
    
    // CAN hardware
    private final CANBus canBus = new CANBus(RobotConstants.RIO_BUS_NAME);

    private final TalonFX leaderMotor = new TalonFX(ElevatorConstants.LEADER_ID, canBus);

    private final TalonFX followerMotor = new TalonFX(ElevatorConstants.FOLLOWER_ID, canBus);

    // Reusable control requests
    private final DynamicMotionMagicVoltage motionRequest = new DynamicMotionMagicVoltage(0, ElevatorConstants.VELOCITY, ElevatorConstants.ACCELERATION).withSlot(0);
    
    private Position selectedPosition = Position.STORE;

    TalonFXConfiguration config = new TalonFXConfiguration();

    private LoggedNetworkNumber logMMVeloc = new LoggedNetworkNumber("/Tuning/Elevator/Velocity", 60);
    private LoggedNetworkNumber logMMAccel = new LoggedNetworkNumber("/Tuning/Elevator/Acceleration", 120);
    private LoggedNetworkNumber logMMKS = new LoggedNetworkNumber("/Tuning/Elevator/KS", 0.15);
    private LoggedNetworkNumber logMMKV = new LoggedNetworkNumber("/Tuning/Elevator/KV", 0.54);
    private LoggedNetworkNumber logMMKA = new LoggedNetworkNumber("/Tuning/Elevator/KA", 0.01);
    private LoggedNetworkNumber logMMKP = new LoggedNetworkNumber("/Tuning/Elevator/KP", 5);
    private LoggedNetworkNumber logMMKI = new LoggedNetworkNumber("/Tuning/Elevator/KI", 0);
    private LoggedNetworkNumber logMMKD = new LoggedNetworkNumber("/Tuning/Elevator/KD", 0.1);
    private LoggedNetworkNumber logMMKG = new LoggedNetworkNumber("/Tuning/Elevator/KG", 0.25);


    private double Acceleration = logMMAccel.get();
    private double Velocity = logMMVeloc.get();

    public Elevator() {
        System.out.println("constructed");
        configureMotors();
        CommandScheduler.getInstance().schedule(debug());
    }

    private void configureMotors() {

        // Motor direction and neutral behavior
        config.MotorOutput.NeutralMode = NeutralModeValue.Brake;

        config.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;

        // Sensor reports pulley rotations
        config.Feedback.SensorToMechanismRatio = ElevatorConstants.GEAR_RATIO;

        // PID gains
        config.Slot0.kP = logMMKP.get();
        config.Slot0.kI = logMMKI.get();
        config.Slot0.kD = logMMKD.get();

        // Feedforward gains
        config.Slot0.kS = logMMKS.get();
        config.Slot0.kG = logMMKG.get();
        config.Slot0.kV = logMMKV.get();
        config.Slot0.kA = logMMKA.get();

        config.Slot0.GravityType = GravityTypeValue.Elevator_Static;

        // Current limiting
        config.CurrentLimits.StatorCurrentLimit = ElevatorConstants.STATOR_LIMIT;

        config.CurrentLimits.StatorCurrentLimitEnable = true;

        config.CurrentLimits.SupplyCurrentLimit = ElevatorConstants.SUPPLY_LIMIT;

        config.CurrentLimits.SupplyCurrentLimitEnable = true;

        // Conservative initial voltage limits
        config.Voltage.PeakForwardVoltage = 8.0;
        config.Voltage.PeakReverseVoltage = -8.0;

        // Never wrap elevator position
        config.ClosedLoopGeneral.ContinuousWrap = false;

        // Software travel limits
        config.SoftwareLimitSwitch.ForwardSoftLimitThreshold = ElevatorConstants.MAX_HEIGHT;

        config.SoftwareLimitSwitch.ReverseSoftLimitThreshold = ElevatorConstants.MIN_HEIGHT;

        config.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;

        config.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;

        leaderMotor.getConfigurator().apply(config);

        // The follower does not use its own position
        // to enforce travel limits.
        config.SoftwareLimitSwitch.ForwardSoftLimitEnable = false;

        config.SoftwareLimitSwitch.ReverseSoftLimitEnable = false;

        followerMotor.getConfigurator().apply(config);

        // Keep the leader's output signal fast enough
        // for the follower to track.
        leaderMotor.getMotorVoltage().setUpdateFrequency(100);
        followerMotor.setControl(new Follower(ElevatorConstants.LEADER_ID, MotorAlignmentValue.Opposed));

        motionRequest.withAcceleration(logMMAccel.get());
        motionRequest.withVelocity(logMMVeloc.get());
    }

    // -----------------------------
    // Sensor measurements
    // -----------------------------

    public double getHeight() {
        return leaderMotor.getPosition().getValueAsDouble();
    }

    public double getVelocity() {
        return leaderMotor.getVelocity().getValueAsDouble();
    }

    public boolean isAtTarget() {
        return Math.abs(selectedPosition.rotations - getHeight()) <= ElevatorConstants.POSITION_TOLERANCE
            && Math.abs(getVelocity()) <= ElevatorConstants.VELOCITY_TOLERANCE;
    }

    // -----------------------------
    // logger
    // -----------------------------
    private void publishLogs() {
        System.out.println("publishlog");
        Logger.recordOutput("Rebuilt/Elevator/position",leaderMotor.getPosition().getValueAsDouble());
        Logger.recordOutput("Rebuilt/Elevator/intakePos",selectedPosition);
        Logger.recordOutput("Rebuilt/Elevator/veloc",leaderMotor.getVelocity().getValueAsDouble());
        Logger.recordOutput("Rebuilt/Elevator/motorVoltage",leaderMotor.getMotorVoltage().getValueAsDouble());
        Logger.recordOutput("Rebuilt/Elevator/supplyCurrent",leaderMotor.getSupplyCurrent().getValueAsDouble());
        Logger.recordOutput("Rebuilt/Elevator/supplyVoltage",leaderMotor.getSupplyVoltage().getValueAsDouble());
    }

    public void updateIntakeConstants() {

        boolean updateIntakeVals = false;

        updateIntakeVals = (config.Slot0.kS != logMMKS.get())
                    || (config.Slot0.kV != logMMKV.get())
                    || (config.Slot0.kA != logMMKA.get())
                    || (config.Slot0.kP != logMMKP.get())
                    || (config.Slot0.kD != logMMKD.get())
                    || (config.Slot0.kI != logMMKI.get())
                    || (config.Slot0.kG != logMMKG.get())
                    || (Velocity != logMMVeloc.get())
                    || (Acceleration != logMMAccel.get());
        
        if (updateIntakeVals) {
            configureMotors();
        }
    }

    // -----------------------------
    // Elevator zeroing
    // -----------------------------
    public boolean zeroing() {
        leaderMotor.setVoltage(-1);
        
        if (getVelocity() < 0.5 && getVelocity() > -0.5) {
            leaderMotor.setVoltage(0);
            leaderMotor.setPosition(0);
            return true;    
        }
        return false;
    }

    // -----------------------------
    // Scoring selection
    // -----------------------------

    public void selectPosition(Position position) {
        selectedPosition = position;
    }

    public Position getSelectedPosition() {
        return selectedPosition;
    }

    public static synchronized Elevator getInstance() {
        System.out.println("MADE ELEVATOR");
        if (instance == null) {
            instance = new Elevator();
        }
        return instance;
    }
    // -----------------------------
    // Dynamic Motion Magic
    // -----------------------------

    private void moveToHeight() {
        leaderMotor.setControl(motionRequest.withPosition(selectedPosition.rotations));
    }

    public Command zero() {
        var command = Commands.waitUntil(() -> zeroing())
            .withInterruptBehavior(Command.InterruptionBehavior.kCancelIncoming) // Blocks other commands from interrupting it
            .withName("Zero");
        
        // Assigns ownership of this subsystem to the command
        command.addRequirements(this); 
        
        return command;
    }
    private Command debug() {
        return Commands.run(()-> {
            publishLogs();
            updateIntakeConstants();
            System.out.println("ran?");
        }).withName("Elevator Debug");
    } 

    public Command setState(Position position) {

        return Commands.runOnce(
            ()-> {selectedPosition = position;
            moveToHeight();}
        ).withName("Set State: "+position);
    }
}
