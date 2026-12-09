package frc.robot.subsystems.arm;

import org.littletonrobotics.junction.Logger;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.RobotConstants;

/** Controls arm rotation. End-effector rollers are controlled by EndEffector. */
public class Arm extends SubsystemBase {
    public enum ArmState {
        IDLE,
        MOVING,
        HOLDING
    }

    public enum ArmGoal {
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

    private final TalonFX armMotor = new TalonFX(
            ArmConstants.DeviceIDs.kArmMotorID, RobotConstants.MAIN_SYSTEMS_CANBUS);
    private final TalonFX armFollower = ArmConstants.DeviceIDs.kArmFollowerID >= 0
            ? new TalonFX(ArmConstants.DeviceIDs.kArmFollowerID, RobotConstants.MAIN_SYSTEMS_CANBUS)
            : null;
    private final CANcoder armCANcoder = new CANcoder(
            ArmConstants.DeviceIDs.kArmCANcoderID, RobotConstants.MAIN_SYSTEMS_CANBUS);

    private final MotionMagicVoltage positionRequest = new MotionMagicVoltage(0)
            .withEnableFOC(RobotConstants.ENABLE_FOC);
    private final NeutralOut neutralRequest = new NeutralOut();

    private ArmState state = ArmState.IDLE;
    private double targetAngleDegrees = 0.0;
    private ArmGoal requestedGoal;

    public Arm() {
        configureArm();
    }

    private void configureArm() {
        CANcoderConfiguration encoderConfig = new CANcoderConfiguration();
        encoderConfig.MagnetSensor.MagnetOffset = ArmConstants.kCANcoderMagnetOffsetRotations;
        encoderConfig.MagnetSensor.SensorDirection = ArmConstants.kCANcoderClockwisePositive
                ? SensorDirectionValue.Clockwise_Positive
                : SensorDirectionValue.CounterClockwise_Positive;
        armCANcoder.getConfigurator().apply(encoderConfig);

        TalonFXConfiguration motorConfig = new TalonFXConfiguration();
        motorConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        motorConfig.MotorOutput.Inverted = ArmConstants.kArmMotorInverted;
        motorConfig.Feedback.FeedbackRemoteSensorID = ArmConstants.DeviceIDs.kArmCANcoderID;
        motorConfig.Feedback.FeedbackSensorSource =
                com.ctre.phoenix6.signals.FeedbackSensorSourceValue.RemoteCANcoder;
        motorConfig.Feedback.SensorToMechanismRatio = ArmConstants.getCANcoderRotationsPerArmRotation();
        motorConfig.Slot0.kP = ArmConstants.kP;
        motorConfig.Slot0.kI = ArmConstants.kI;
        motorConfig.Slot0.kD = ArmConstants.kD;
        motorConfig.Slot0.kG = ArmConstants.kG;
        motorConfig.Slot0.GravityType = GravityTypeValue.Arm_Cosine;
        motorConfig.MotionMagic.MotionMagicCruiseVelocity = ArmConstants.kMotionMagicCruiseVelocity;
        motorConfig.MotionMagic.MotionMagicAcceleration = ArmConstants.kMotionMagicAcceleration;
        motorConfig.SoftwareLimitSwitch.ReverseSoftLimitThreshold =
                ArmConstants.kMinimumArmPositionRotations;
        motorConfig.SoftwareLimitSwitch.ForwardSoftLimitThreshold =
                ArmConstants.kMaximumArmPositionRotations;
        // TODO: Enable both soft-limit flags after the CANcoder scale, offset, and arm bounds are measured.
        armMotor.getConfigurator().apply(motorConfig);

        if (armFollower != null) {
            TalonFXConfiguration followerConfig = new TalonFXConfiguration();
            followerConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
            armFollower.getConfigurator().apply(followerConfig);
            armFollower.setControl(new Follower(armMotor.getDeviceID(), ArmConstants.kFollowerAlignment));
        }
    }

    /** Requests an arm angle in degrees. */
    public void setTargetAngleDegrees(double angleDegrees) {
        targetAngleDegrees = angleDegrees;
        requestedGoal = null;
        state = ArmState.MOVING;
    }

    /** Requests one of the named Reefscape arm positions. */
    public void moveToGoal(ArmGoal goal) {
        requestedGoal = goal;
        targetAngleDegrees = switch (goal) {
            case EMPTY_ARM_DEFAULT -> ArmConstants.kEmptyArmDefaultAngleDegrees;
            case CORAL_PICKUP -> ArmConstants.kCoralPickupAngleDegrees;
            case CORAL_L1_INTAKE_SIDE -> ArmConstants.kCoralL1IntakeSideAngleDegrees;
            case CORAL_L1_NON_INTAKE_SIDE -> ArmConstants.kCoralL1NonIntakeSideAngleDegrees;
            case CORAL_L2_INTAKE_SIDE -> ArmConstants.kCoralL2IntakeSideAngleDegrees;
            case CORAL_L2_NON_INTAKE_SIDE -> ArmConstants.kCoralL2NonIntakeSideAngleDegrees;
            case CORAL_L3_INTAKE_SIDE -> ArmConstants.kCoralL3IntakeSideAngleDegrees;
            case CORAL_L3_NON_INTAKE_SIDE -> ArmConstants.kCoralL3NonIntakeSideAngleDegrees;
            case CORAL_L4_INTAKE_SIDE -> ArmConstants.kCoralL4IntakeSideAngleDegrees;
            case CORAL_L4_NON_INTAKE_SIDE -> ArmConstants.kCoralL4NonIntakeSideAngleDegrees;
            case ALGAE_INTAKE -> ArmConstants.kAlgaeIntakeAngleDegrees;
            case ALGAE_STORE -> ArmConstants.kAlgaeStoreAngleDegrees;
            case ALGAE_BETWEEN_L2_L3_INTAKE_SIDE -> ArmConstants.kAlgaeBetweenL2L3IntakeSideAngleDegrees;
            case ALGAE_BETWEEN_L2_L3_NON_INTAKE_SIDE -> ArmConstants.kAlgaeBetweenL2L3NonIntakeSideAngleDegrees;
            case ALGAE_BETWEEN_L3_L4_INTAKE_SIDE -> ArmConstants.kAlgaeBetweenL3L4IntakeSideAngleDegrees;
            case ALGAE_BETWEEN_L3_L4_NON_INTAKE_SIDE -> ArmConstants.kAlgaeBetweenL3L4NonIntakeSideAngleDegrees;
            case BARGE_INTAKE_SIDE -> ArmConstants.kBargeIntakeSideAngleDegrees;
            case BARGE_NON_INTAKE_SIDE -> ArmConstants.kBargeNonIntakeSideAngleDegrees;
        };
        state = ArmState.MOVING;
    }

    /** Holds the current CANcoder position. */
    public void holdCurrentPosition() {
        targetAngleDegrees = getAngleDegrees();
        state = ArmState.HOLDING;
    }

    public void stop() {
        state = ArmState.IDLE;
    }

    public double getAngleDegrees() {
        return armMotor.getPosition().getValueAsDouble() * 360.0;
    }

    public double getTargetAngleDegrees() {
        return targetAngleDegrees;
    }

    public ArmState getState() {
        return state;
    }

    public boolean isAtTarget(double toleranceDegrees) {
        return Math.abs(targetAngleDegrees - getAngleDegrees()) <= toleranceDegrees;
    }

    @Override
    public void periodic() {
        if (state == ArmState.MOVING || state == ArmState.HOLDING) {
            armMotor.setControl(positionRequest.withPosition(targetAngleDegrees / 360.0));
            if (state == ArmState.MOVING && isAtTarget(ArmConstants.kPositionToleranceDegrees)) {
                state = ArmState.HOLDING;
            }
        } else {
            armMotor.setControl(neutralRequest);
        }

        Logger.recordOutput("Arm/State", state.name());
        Logger.recordOutput("Arm/Goal", requestedGoal == null ? "MANUAL" : requestedGoal.name());
        Logger.recordOutput("Arm/AngleDegrees", getAngleDegrees());
        Logger.recordOutput("Arm/TargetAngleDegrees", targetAngleDegrees);
        Logger.recordOutput("Arm/MotorVoltage", armMotor.getMotorVoltage().getValueAsDouble());
        Logger.recordOutput("Arm/MotorCurrent", armMotor.getSupplyCurrent().getValueAsDouble());
        Logger.recordOutput("Arm/CANcoderPosition", armCANcoder.getPosition().getValueAsDouble());
    }
}
