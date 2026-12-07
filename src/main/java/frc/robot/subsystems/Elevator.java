package frc.robot.subsystems;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import java.util.function.DoubleSupplier;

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

import frc.robot.RobotConstants;

// TODO: General thoughts: Add a logger so you can tune, use logged network numbers so you don't have to change it all in code over and over again
// TODO: Add a way you can just go from close to max elevator height to 0 so that way you can PID tune
public class Elevator extends SubsystemBase {

    // Elevator states
    public enum Position {

        STORE(ElevatorConstants.STORE),
        L1(ElevatorConstants.LEVEL_1),
        L2(ElevatorConstants.LEVEL_2),
        L3(ElevatorConstants.LEVEL_3),
        L4(ElevatorConstants.LEVEL_4);

        public final double inches;

        Position(double inches) {
            this.inches = inches;
        }
    }

    private static Elevator instance;
    
    // CAN hardware
    private final CANBus canBus = new CANBus(RobotConstants.RIO_BUS_NAME);

    private final TalonFX leader = new TalonFX(ElevatorConstants.LEADER_ID, canBus);

    private final TalonFX follower = new TalonFX(ElevatorConstants.FOLLOWER_ID, canBus);

    // Reusable control requests
    private final DynamicMotionMagicVoltage motionRequest = new DynamicMotionMagicVoltage(0, 0, 0).withSlot(0);

    private final NeutralOut neutralRequest = new NeutralOut();

    private final Follower followerRequest = new Follower(ElevatorConstants.LEADER_ID, MotorAlignmentValue.Aligned);
    
    private Position selectedPosition = Position.STORE;


    public Elevator() {
        configureMotors();
    }

    private void configureMotors() {

        TalonFXConfiguration config = new TalonFXConfiguration();

        // Motor direction and neutral behavior
        config.MotorOutput.NeutralMode = NeutralModeValue.Brake;

        config.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;

        // Sensor reports pulley rotations
        config.Feedback.SensorToMechanismRatio = ElevatorConstants.GEAR_RATIO;

        // PID gains
        config.Slot0.kP = ElevatorConstants.KP;
        config.Slot0.kI = ElevatorConstants.KI;
        config.Slot0.kD = ElevatorConstants.KD;

        // Feedforward gains
        config.Slot0.kS = ElevatorConstants.KS;
        config.Slot0.kG = ElevatorConstants.KG;
        config.Slot0.kV = ElevatorConstants.KV;
        config.Slot0.kA = ElevatorConstants.KA;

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

        // TODO: Don't use inches just use rotations and revs that can be measured easily with logging!
        // Software travel limits
        config.SoftwareLimitSwitch.ForwardSoftLimitThreshold =inchesToRotations(ElevatorConstants.MAX_HEIGHT);

        config.SoftwareLimitSwitch.ReverseSoftLimitThreshold = inchesToRotations(ElevatorConstants.MIN_HEIGHT);

        config.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;

        config.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;

        leader.getConfigurator().apply(config);

        // The follower does not use its own position
        // to enforce travel limits.
        config.SoftwareLimitSwitch.ForwardSoftLimitEnable = false;

        config.SoftwareLimitSwitch.ReverseSoftLimitEnable = false;

        follower.getConfigurator().apply(config);

        // Keep the leader's output signal fast enough
        // for the follower to track.
        leader.getMotorVoltage().setUpdateFrequency(100);

        follower.setControl(followerRequest);
    }

    // -----------------------------
    // Unit conversions
    // -----------------------------

    // TODO: Don't use inches just use rotations and revs that can be measured easily with logging!
    public static double inchesToRotations(double inches) {
        return inches / ElevatorConstants.INCHES_PER_ROTATION;
    }

    public static double rotationsToInches(double rotations) {
        return rotations * ElevatorConstants.INCHES_PER_ROTATION;
    }

    // -----------------------------
    // Sensor measurements
    // -----------------------------

    public double getHeight() {
        return rotationsToInches(leader.getPosition().getValueAsDouble());
    }

    public double getVelocity() {
        return leader.getVelocity().getValueAsDouble();
    }

    public boolean isAtTarget() {
        return Math.abs(selectedPosition.inches - getHeight()) <= ElevatorConstants.POSITION_TOLERANCE
            && Math.abs(getVelocity()) <= ElevatorConstants.VELOCITY_TOLERANCE;
    }

    // -----------------------------
    // Elevator zeroing
    // -----------------------------

    // Only call when the carriage is physically
    // confirmed to be at its bottom reference.
    public boolean zeroing() {
        leader.setVoltage(-1);
        
        if (getVelocity() < 1) {
            leader.setVoltage(0);
            leader.setPosition(0);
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

    public static Elevator getInstance() {
        if (instance == null) {
            instance = new Elevator();
        }
        return instance;
    }
    // -----------------------------
    // Dynamic Motion Magic
    // -----------------------------

    private void moveToHeight() {
        leader.setControl(motionRequest.withPosition(inchesToRotations(selectedPosition.inches)));
    }

    // TODO: Motion magic handles this for you, all you need to do is setControl you don't need to manually check tolerances and stuff
    public Command moveTo() {
        return  Commands.runOnce(
                () -> moveToHeight())
        .andThen(
            Commands.waitUntil(
                ()->isAtTarget())
        ).andThen(
            Commands.runOnce(
                ()-> leader.setControl(neutralRequest)
            )
        ).withName("Elevator move");
        }

    public Command zero() {
        var command = Commands.waitUntil(() -> zeroing())
            .withInterruptBehavior(Command.InterruptionBehavior.kCancelIncoming) // Blocks other commands from interrupting it
            .withName("Zero");
        
        // Assigns ownership of this subsystem to the command
        command.addRequirements(this); 
        
        return command;
    }

    public Command setState(Position position) {

        return Commands.runOnce(
            ()-> selectedPosition = position
        ).andThen(
            Commands.runOnce(()-> moveTo())
        ).withName("Set State: "+position);
    }
}
