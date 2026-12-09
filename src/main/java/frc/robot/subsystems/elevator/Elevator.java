package frc.robot.subsystems.elevator;

import org.littletonrobotics.junction.Logger;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.RobotConstants;

/** Controls the two-motor Reefscape elevator. */
public class Elevator extends SubsystemBase {
    public enum ElevatorState {
        IDLE,
        MOVING,
        HOLDING
    }

    public enum ElevatorGoal {
        STORE,
        EMPTY_ARM_DEFAULT,
        CORAL_PICKUP,
        CORAL_L1_INTAKE_SIDE,
        CORAL_L1_NON_INTAKE_SIDE,
        CORAL_L2_INTAKE_SIDE,
        CORAL_L2_NON_INTAKE_SIDE,
        CORAL_L3_INTAKE_SIDE,
        CORAL_L3_NON_INTAKE_SIDE,
        CORAL_L4_INTAKE_SIDE,
        CORAL_L4_NON_INTAKE_SIDE,
        ALGAE_INTAKE,
        ALGAE_STORE,
        ALGAE_BETWEEN_L2_L3_INTAKE_SIDE,
        ALGAE_BETWEEN_L2_L3_NON_INTAKE_SIDE,
        ALGAE_BETWEEN_L3_L4_INTAKE_SIDE,
        ALGAE_BETWEEN_L3_L4_NON_INTAKE_SIDE,
        BARGE_INTAKE_SIDE,
        BARGE_NON_INTAKE_SIDE
    }

    private final TalonFX leaderMotor = new TalonFX(
            ElevatorConstants.DeviceIDs.kLeaderMotorID, RobotConstants.MAIN_SYSTEMS_CANBUS);
    private final TalonFX followerMotor = new TalonFX(
            ElevatorConstants.DeviceIDs.kFollowerMotorID, RobotConstants.MAIN_SYSTEMS_CANBUS);

    private final MotionMagicVoltage positionRequest = new MotionMagicVoltage(0)
            .withEnableFOC(RobotConstants.ENABLE_FOC);
    private final NeutralOut neutralRequest = new NeutralOut();

    private ElevatorState state = ElevatorState.IDLE;
    private double targetHeightMeters = ElevatorConstants.kStoreHeightMeters;

    public Elevator() {
        configureMotors();
    }

    private void configureMotors() {
        TalonFXConfiguration motorConfig = new TalonFXConfiguration();
        motorConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        motorConfig.MotorOutput.Inverted = ElevatorConstants.kLeaderInverted;
        motorConfig.Slot0.kP = ElevatorConstants.kP;
        motorConfig.Slot0.kI = ElevatorConstants.kI;
        motorConfig.Slot0.kD = ElevatorConstants.kD;
        motorConfig.Slot0.kG = ElevatorConstants.kG;
        motorConfig.Slot0.GravityType = GravityTypeValue.Elevator_Static;
        motorConfig.MotionMagic.MotionMagicCruiseVelocity = ElevatorConstants.kMotionMagicCruiseVelocity;
        motorConfig.MotionMagic.MotionMagicAcceleration = ElevatorConstants.kMotionMagicAcceleration;
        motorConfig.SoftwareLimitSwitch.ReverseSoftLimitThreshold =
                ElevatorConstants.kMinimumMotorPositionRotations;
        motorConfig.SoftwareLimitSwitch.ForwardSoftLimitThreshold =
                ElevatorConstants.kMaximumMotorPositionRotations;
        // TODO: Enable both soft-limit flags after the carriage scale and zero are measured.
        leaderMotor.getConfigurator().apply(motorConfig);

        TalonFXConfiguration followerConfig = new TalonFXConfiguration();
        followerConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        followerMotor.getConfigurator().apply(followerConfig);
        followerMotor.setControl(new Follower(
                leaderMotor.getDeviceID(), ElevatorConstants.kFollowerAlignment));
    }

    /** Requests an elevator height in meters from the retracted position. */
    public void setTargetHeightMeters(double heightMeters) {
        targetHeightMeters = heightMeters;
        state = ElevatorState.MOVING;
    }

    /** Requests one of the named elevator goals. */
    public void moveToGoal(ElevatorGoal goal) {
        switch (goal) {
            case STORE -> setTargetHeightMeters(ElevatorConstants.kStoreHeightMeters);
            case EMPTY_ARM_DEFAULT -> setTargetHeightMeters(ElevatorConstants.kEmptyArmDefaultHeightMeters);
            case CORAL_PICKUP -> setTargetHeightMeters(ElevatorConstants.kCoralPickupHeightMeters);
            case CORAL_L1_INTAKE_SIDE -> setTargetHeightMeters(ElevatorConstants.kCoralL1IntakeSideHeightMeters);
            case CORAL_L1_NON_INTAKE_SIDE -> setTargetHeightMeters(ElevatorConstants.kCoralL1NonIntakeSideHeightMeters);
            case CORAL_L2_INTAKE_SIDE -> setTargetHeightMeters(ElevatorConstants.kCoralL2IntakeSideHeightMeters);
            case CORAL_L2_NON_INTAKE_SIDE -> setTargetHeightMeters(ElevatorConstants.kCoralL2NonIntakeSideHeightMeters);
            case CORAL_L3_INTAKE_SIDE -> setTargetHeightMeters(ElevatorConstants.kCoralL3IntakeSideHeightMeters);
            case CORAL_L3_NON_INTAKE_SIDE -> setTargetHeightMeters(ElevatorConstants.kCoralL3NonIntakeSideHeightMeters);
            case CORAL_L4_INTAKE_SIDE -> setTargetHeightMeters(ElevatorConstants.kCoralL4IntakeSideHeightMeters);
            case CORAL_L4_NON_INTAKE_SIDE -> setTargetHeightMeters(ElevatorConstants.kCoralL4NonIntakeSideHeightMeters);
            case ALGAE_INTAKE -> setTargetHeightMeters(ElevatorConstants.kAlgaeIntakeHeightMeters);
            case ALGAE_STORE -> setTargetHeightMeters(ElevatorConstants.kAlgaeStoreHeightMeters);
            case ALGAE_BETWEEN_L2_L3_INTAKE_SIDE -> setTargetHeightMeters(ElevatorConstants.kAlgaeBetweenL2L3IntakeSideHeightMeters);
            case ALGAE_BETWEEN_L2_L3_NON_INTAKE_SIDE -> setTargetHeightMeters(ElevatorConstants.kAlgaeBetweenL2L3NonIntakeSideHeightMeters);
            case ALGAE_BETWEEN_L3_L4_INTAKE_SIDE -> setTargetHeightMeters(ElevatorConstants.kAlgaeBetweenL3L4IntakeSideHeightMeters);
            case ALGAE_BETWEEN_L3_L4_NON_INTAKE_SIDE -> setTargetHeightMeters(ElevatorConstants.kAlgaeBetweenL3L4NonIntakeSideHeightMeters);
            case BARGE_INTAKE_SIDE -> setTargetHeightMeters(ElevatorConstants.kBargeIntakeSideHeightMeters);
            case BARGE_NON_INTAKE_SIDE -> setTargetHeightMeters(ElevatorConstants.kBargeNonIntakeSideHeightMeters);
        }
    }

    /** Holds the current encoder position. */
    public void holdCurrentPosition() {
        targetHeightMeters = getHeightMeters();
        state = ElevatorState.HOLDING;
    }

    public void stop() {
        state = ElevatorState.IDLE;
    }

    public double getHeightMeters() {
        return leaderMotor.getPosition().getValueAsDouble()
                * ElevatorConstants.kCarriageMetersPerMotorRotation;
    }

    public double getTargetHeightMeters() {
        return targetHeightMeters;
    }

    public double getVelocityMetersPerSecond() {
        return leaderMotor.getVelocity().getValueAsDouble()
                * ElevatorConstants.kCarriageMetersPerMotorRotation;
    }

    public ElevatorState getState() {
        return state;
    }

    public boolean isAtTarget(double toleranceMeters) {
        return Math.abs(targetHeightMeters - getHeightMeters()) <= toleranceMeters;
    }

    @Override
    public void periodic() {
        if (state == ElevatorState.MOVING || state == ElevatorState.HOLDING) {
            double targetMotorRotations =
                    targetHeightMeters / ElevatorConstants.kCarriageMetersPerMotorRotation;
            leaderMotor.setControl(positionRequest.withPosition(targetMotorRotations));
        } else {
            leaderMotor.setControl(neutralRequest);
        }

        if (state == ElevatorState.MOVING && isAtTarget(ElevatorConstants.kPositionToleranceMeters)) {
            state = ElevatorState.HOLDING;
        }

        Logger.recordOutput("Elevator/State", state.name());
        Logger.recordOutput("Elevator/HeightMeters", getHeightMeters());
        Logger.recordOutput("Elevator/TargetHeightMeters", targetHeightMeters);
        Logger.recordOutput("Elevator/VelocityMetersPerSecond", getVelocityMetersPerSecond());
        Logger.recordOutput("Elevator/LeaderPositionRotations", leaderMotor.getPosition().getValueAsDouble());
        Logger.recordOutput("Elevator/FollowerPositionRotations", followerMotor.getPosition().getValueAsDouble());
        Logger.recordOutput("Elevator/LeaderSupplyCurrent", leaderMotor.getSupplyCurrent().getValueAsDouble());
        Logger.recordOutput("Elevator/FollowerSupplyCurrent", followerMotor.getSupplyCurrent().getValueAsDouble());
        Logger.recordOutput("Elevator/LeaderVoltage", leaderMotor.getMotorVoltage().getValueAsDouble());
    }
}
