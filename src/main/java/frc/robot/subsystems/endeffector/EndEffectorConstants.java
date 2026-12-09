package frc.robot.subsystems.endeffector;

/** End-effector motor IDs, voltages, and provisional possession thresholds. */
public final class EndEffectorConstants {
    private EndEffectorConstants() {}

    public static final class DeviceIDs {
        // Add the actual motor IDs when the end-effector motor count and wiring are confirmed.
        public static final int[] kMotorIDs = {};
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
}
