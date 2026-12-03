package frc.robot.subsystems;

import edu.wpi.first.wpilibj2.command.Command;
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

import java.util.function.DoubleSupplier;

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

    // CAN hardware
    private final CANBus canBus = new CANBus(RobotConstants.RIO_BUS_NAME);

    private final TalonFX leader = new TalonFX(ElevatorConstants.LEADER_ID, canBus);

    private final TalonFX follower = new TalonFX(ElevatorConstants.FOLLOWER_ID, canBus);

    // Reusable control requests
    private final DynamicMotionMagicVoltage motionRequest = new DynamicMotionMagicVoltage(0, 0, 0).withSlot(0);

    private final NeutralOut neutralRequest = new NeutralOut();

    private final Follower followerRequest =
        new Follower(
            ElevatorConstants.LEADER_ID,
            MotorAlignmentValue.Aligned
        );

    // Cached sensor signals
    // private final varPlaceholder unused = null;
    
    private Position selectedPosition = Position.STORE;

    private double targetHeight = ElevatorConstants.STORE;

    private boolean homed = false;

    private boolean configured = false;

    public Elevator() {

        configured = configureMotors();

        // Store position whenever no other command
        // is controlling the elevator.
        setDefaultCommand(
            moveTo(Position.STORE)
        );
    }

    private boolean configureMotors() {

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

        // Software travel limits
        config.SoftwareLimitSwitch.ForwardSoftLimitThreshold =inchesToRotations(ElevatorConstants.MAX_HEIGHT);

        config.SoftwareLimitSwitch.ReverseSoftLimitThreshold = inchesToRotations(ElevatorConstants.MIN_HEIGHT);

        config.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;

        config.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;

        StatusCode leaderStatus = leader.getConfigurator().apply(config);

        // The follower does not use its own position
        // to enforce travel limits.
        config.SoftwareLimitSwitch.ForwardSoftLimitEnable = false;

        config.SoftwareLimitSwitch.ReverseSoftLimitEnable = false;

        StatusCode followerStatus =follower.getConfigurator().apply(config);

        // Keep the leader's output signal fast enough
        // for the follower to track.
        StatusCode voltageStatus =leader.getMotorVoltage().setUpdateFrequency(100);

        StatusCode followStatus = follower.setControl(followerRequest);

        return leaderStatus.isOK()&& followerStatus.isOK()&& voltageStatus.isOK()&& followStatus.isOK();
    }

    // -----------------------------
    // Unit conversions
    // -----------------------------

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
        return rotationsToInches(leader.getVelocity().getValueAsDouble());
    }

    public double getTargetHeight() {
        return targetHeight;
    }

    public boolean isHomed() {
        return homed;
    }

    public boolean isAtTarget() {

        return configured
            && homed
            && leader.getPosition().getStatus().isOK()
            && leader.getVelocity().getStatus().isOK()
            && Math.abs(targetHeight - getHeight())
                <= ElevatorConstants.POSITION_TOLERANCE
            && Math.abs(getVelocity())
                <= ElevatorConstants.VELOCITY_TOLERANCE;
    }

    // -----------------------------
    // Elevator zeroing
    // -----------------------------

    // Only call when the carriage is physically
    // confirmed to be at its bottom reference.
    public void zeroAtBottom() {

        StatusCode status = leader.setPosition(0);

        homed = configured && status.isOK();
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

    // -----------------------------
    // Dynamic Motion Magic
    // -----------------------------

    private void setHeight(double requestedHeight) {

        if (!configured || !homed
            || !leader.getPosition().getStatus().isOK()) {

            leader.setControl(neutralRequest);
            return;
        }

        targetHeight = Math.max(
            ElevatorConstants.MIN_HEIGHT,
            Math.min(ElevatorConstants.MAX_HEIGHT, requestedHeight)
        );

        boolean raising = targetHeight >= getHeight();

        double velocity = raising
            ? ElevatorConstants.UP_VELOCITY
            : ElevatorConstants.DOWN_VELOCITY;

        double acceleration = raising
            ? ElevatorConstants.UP_ACCELERATION
            : ElevatorConstants.DOWN_ACCELERATION;

        double jerk = raising
            ? ElevatorConstants.UP_JERK
            : ElevatorConstants.DOWN_JERK;

        // Convert linear motion parameters into
        // pulley rotations for CTRE.
        StatusCode status = leader.setControl(
            motionRequest
                .withPosition(
                    inchesToRotations(targetHeight)
                )
                .withVelocity(
                    inchesToRotations(velocity)
                )
                .withAcceleration(
                    inchesToRotations(acceleration)
                )
                .withJerk(
                    inchesToRotations(jerk)
                )
        );

        if (!status.isOK()) {
            configured = false;
            leader.setControl(neutralRequest);
        }
    }

    public Command moveTo(Position position) {
    return run(
        () -> setHeight(position.inches)
    ).withName("Elevator " + position.name());
    }

    public Command moveToHeight(DoubleSupplier height) {
    return run(
        () -> setHeight(height.getAsDouble())
    ).withName("Elevator Dynamic Height");
    }

    public Command scoreSelected() {
    return run(
        () -> setHeight(selectedPosition.inches)
    ).withName("Elevator Scoring");
    }

    public Command store() {
    return moveTo(Position.STORE);
    }
}
