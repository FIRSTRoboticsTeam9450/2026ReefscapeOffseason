package frc.robot.subsystems.endeffector;

/** End-effector motor IDs, voltages, and provisional possession thresholds. */
public final class EndEffectorConstants {
    private EndEffectorConstants() {}

    public static final class DeviceIDs {
        public static final int kMotorID = -1; // TODO: Fill in the end-effector motor CAN ID.
    }

    // Fill these in after checking roller direction and testing the mechanism.
    public static final double kCoralIntakeVoltage = 0.0;
    public static final double kAlgaeIntakeVoltage = 0.0;
    public static final double kCoralHoldVoltage = 0.0; // Coral can be held with rollers stopped.
    public static final double kAlgaeHoldVoltage = 0.0;
    public static final double kCoralOuttakeVoltage = 0.0;
    public static final double kAlgaeOuttakeVoltage = 0.0;

    // Optional, provisional evidence only; this does not prove possession.
    public static final double kPossiblePieceCurrentAmps = Double.NaN;
    public static final double kPossiblePieceMaxVelocityRotationsPerSecond = Double.NaN;

    // Replace these model estimates with measurements from the finished robot.
    public static final int kSimulationMotorID = 5;
    public static final double kSimulationIntakeVoltage = 5.0;
    public static final double kSimulationOuttakeVoltage = -5.0;
    public static final double kSimulationGearReduction = 4.0;
    public static final double kSimulationMomentOfInertiaKgMetersSquared = 0.002;
}
