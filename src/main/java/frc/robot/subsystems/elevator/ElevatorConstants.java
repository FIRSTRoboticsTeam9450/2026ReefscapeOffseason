package frc.robot.subsystems.elevator;

import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;

import edu.wpi.first.math.util.Units;

public final class ElevatorConstants {
    private ElevatorConstants() {}

    public static final class DeviceIDs {
        public static final int kLeaderMotorID = -1; // TODO: Fill in both Kraken CAN IDs.
        public static final int kFollowerMotorID = -1;
    }

    // Confirm follower direction after checking the motor mounting and wiring.
    public static final MotorAlignmentValue kFollowerAlignment = MotorAlignmentValue.Aligned;
    public static final InvertedValue kLeaderInverted = InvertedValue.CounterClockwise_Positive;

    public static final double kGearReduction = 4.5;
    public static final double kPulleyDiameterInches = 1.5;
    public static final double kBeltMetersPerMotorRotation =
            Units.inchesToMeters(Math.PI * kPulleyDiameterInches / kGearReduction);
    public static final double kTotalTravelMeters = Units.inchesToMeters(72.0);
    public static final double kStoreHeightMeters = Units.inchesToMeters(24.0);

    // This is the preliminary belt conversion. Confirm the continuous rigging before relying on it
    // as carriage height per motor rotation.
    public static final double kCarriageMetersPerMotorRotation = kBeltMetersPerMotorRotation;
    public static final double kPositionToleranceMeters = 0.025; // Tune after measuring the carriage.

    // Placeholder motor-rotation bounds. Measure after confirming the belt conversion and elevator zero.
    public static final double kMinimumMotorPositionRotations = 0.0;
    public static final double kMaximumMotorPositionRotations = 0.0;

    // Reefscape scoring positions.
    public static final double kEmptyArmDefaultHeightMeters = Double.NaN; // Slightly raised for coral readiness.
    public static final double kCoralPickupHeightMeters = Double.NaN;

    public static final double kCoralL1IntakeSideHeightMeters = Double.NaN;
    public static final double kCoralL1NonIntakeSideHeightMeters = Double.NaN;
    public static final double kCoralL2IntakeSideHeightMeters = Double.NaN;
    public static final double kCoralL2NonIntakeSideHeightMeters = Double.NaN;
    public static final double kCoralL3IntakeSideHeightMeters = Double.NaN;
    public static final double kCoralL3NonIntakeSideHeightMeters = Double.NaN;
    public static final double kCoralL4IntakeSideHeightMeters = Double.NaN;
    public static final double kCoralL4NonIntakeSideHeightMeters = Double.NaN;

    public static final double kAlgaeIntakeHeightMeters = Double.NaN;
    public static final double kAlgaeStoreHeightMeters = Double.NaN;
    public static final double kAlgaeBetweenL2L3IntakeSideHeightMeters = Double.NaN;
    public static final double kAlgaeBetweenL2L3NonIntakeSideHeightMeters = Double.NaN;
    public static final double kAlgaeBetweenL3L4IntakeSideHeightMeters = Double.NaN;
    public static final double kAlgaeBetweenL3L4NonIntakeSideHeightMeters = Double.NaN;
    public static final double kBargeIntakeSideHeightMeters = kTotalTravelMeters;
    public static final double kBargeNonIntakeSideHeightMeters = kTotalTravelMeters;

    // Motion Magic values are in motor rotations and motor rotations per second.
    public static final double kS = 0.0;
    public static final double kV = 0.0;
    public static final double kA = 0.0;
    public static final double kP = 0.0; // TODO: Tune on the robot.
    public static final double kI = 0.0;
    public static final double kD = 0.0;
    public static final double kG = 0.0; // TODO: Tune gravity feedforward in volts.
    public static final double kMotionMagicCruiseVelocity = 0.0;
    public static final double kMotionMagicAcceleration = 0.0;
    public static final double kMotionMagicJerk = 0.0;

    // Replace these model estimates with measurements from the finished robot.
    public static final int kSimulationLeaderMotorID = 3;
    public static final int kSimulationFollowerMotorID = 4;
    public static final double kSimulationCarriageMassKg = 12.0;
    public static final double kSimulationStartingHeightMeters = kStoreHeightMeters;
    public static final double kSimulationS = 0.1;
    public static final double kSimulationV = 0.12;
    public static final double kSimulationA = 0.01;
    public static final double kSimulationP = 0.12;
    public static final double kSimulationG = 0.35;
    public static final double kSimulationCruiseVelocityRotationsPerSecond = 6.0;
    public static final double kSimulationAccelerationRotationsPerSecondSquared = 12.0;
    public static final double kSimulationJerkRotationsPerSecondCubed = 60.0;
}
