package frc.robot.subsystems.arm;

import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;

public final class ArmConstants {
    private ArmConstants() {}

    public static final class DeviceIDs {
        public static final int kArmMotorID = -1; // TODO: Fill in the Reefscape motor CAN ID.
        public static final int kArmFollowerID = -1; // Leave at -1 if there is no follower.
        public static final int kArmCANcoderID = -1; // TODO: Fill in the CANcoder CAN ID.
    }

    // These are different ratios: motor rotations per arm rotation, and motor rotations per
    // CANcoder rotation. The second ratio is used to calculate CANcoder rotations per arm rotation.
    public static final double kMotorRotationsPerArmRotation = 0.0; // TODO: Measure.
    public static final double kMotorRotationsPerCANcoderRotation = 0.0; // TODO: Measure.
    public static final double kCANcoderMagnetOffsetRotations = 0.0; // TODO: Set after arm zero is chosen.
    public static final boolean kCANcoderClockwisePositive = false; // TODO: Check sensor direction.
    public static final InvertedValue kArmMotorInverted = InvertedValue.CounterClockwise_Positive;

    public static double getCANcoderRotationsPerArmRotation() {
        return kMotorRotationsPerArmRotation / kMotorRotationsPerCANcoderRotation;
    }

    // Placeholder arm rotations, as reported through the Talon's CANcoder feedback.
    public static final double kMinimumArmPositionRotations = 0.0;
    public static final double kMaximumArmPositionRotations = 0.0;

    // Reefscape arm angles in degrees. Fill these in from the robot's measured positions.
    public static final double kEmptyArmDefaultAngleDegrees = Double.NaN;
    public static final double kCoralPickupAngleDegrees = Double.NaN;
    public static final double kCoralL1IntakeSideAngleDegrees = Double.NaN;
    public static final double kCoralL1NonIntakeSideAngleDegrees = Double.NaN;
    public static final double kCoralL2IntakeSideAngleDegrees = Double.NaN;
    public static final double kCoralL2NonIntakeSideAngleDegrees = Double.NaN;
    public static final double kCoralL3IntakeSideAngleDegrees = Double.NaN;
    public static final double kCoralL3NonIntakeSideAngleDegrees = Double.NaN;
    public static final double kCoralL4IntakeSideAngleDegrees = Double.NaN;
    public static final double kCoralL4NonIntakeSideAngleDegrees = Double.NaN;
    public static final double kAlgaeIntakeAngleDegrees = Double.NaN;
    public static final double kAlgaeStoreAngleDegrees = Double.NaN;
    public static final double kAlgaeBetweenL2L3IntakeSideAngleDegrees = Double.NaN;
    public static final double kAlgaeBetweenL2L3NonIntakeSideAngleDegrees = Double.NaN;
    public static final double kAlgaeBetweenL3L4IntakeSideAngleDegrees = Double.NaN;
    public static final double kAlgaeBetweenL3L4NonIntakeSideAngleDegrees = Double.NaN;
    public static final double kBargeIntakeSideAngleDegrees = Double.NaN;
    public static final double kBargeNonIntakeSideAngleDegrees = Double.NaN;

    // TODO: Check the follower direction with the arm supported before changing this.
    public static final MotorAlignmentValue kFollowerAlignment = MotorAlignmentValue.Aligned;

    public static final double kS = 0.0;
    public static final double kV = 0.0;
    public static final double kA = 0.0;
    public static final double kP = 0.0; // TODO: Tune on the robot.
    public static final double kI = 0.0;
    public static final double kD = 0.0;
    public static final double kG = 0.0; // TODO: Tune cosine gravity compensation in volts.
    public static final double kGravityArmPositionOffset = 0.0;
    public static final double kMotionMagicCruiseVelocity = 0.0; // Arm rotations per second.
    public static final double kMotionMagicAcceleration = 0.0; // Arm rotations per second squared.
    public static final double kMotionMagicJerk = 0.0; // Arm rotations per second cubed.

    public static final double kPositionToleranceDegrees = 2.0;

    // Replace these model estimates with measurements from the finished robot.
    public static final int kSimulationArmMotorID = 1;
    public static final int kSimulationArmFollowerID = 6;
    public static final int kSimulationCANcoderID = 2;
    public static final double kSimulationMotorRotationsPerArmRotation = 80.0;
    public static final double kSimulationCANcoderRotationsPerArmRotation = 1.0;
    public static final double kSimulationArmLengthMeters = 0.55;
    public static final double kSimulationArmMassKg = 5.0;
    public static final double kSimulationMinimumAngleDegrees = -20.0;
    public static final double kSimulationMaximumAngleDegrees = 120.0;
    public static final double kSimulationStartingAngleDegrees = 0.0;
    public static final double kSimulationS = 0.1;
    public static final double kSimulationV = 9.6;
    public static final double kSimulationA = 0.08;
    public static final double kSimulationP = 12.0;
    public static final double kSimulationG = 0.4;
    public static final double kSimulationCruiseVelocityRotationsPerSecond = 0.35;
    public static final double kSimulationAccelerationRotationsPerSecondSquared = 0.7;
    public static final double kSimulationJerkRotationsPerSecondCubed = 3.5;
}
