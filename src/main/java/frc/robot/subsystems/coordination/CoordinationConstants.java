package frc.robot.subsystems.coordination;

/** Measured geometry values used by the mechanism collision checks. */
public final class CoordinationConstants {
    private CoordinationConstants() {}

    // Measure these from the Reefscape mechanism before using them in the transition logic.
    // The angle interval is where the arm can intersect the intake while the elevator is low.
    public static final double kArmIntakeCollisionMinAngleDegrees = Double.NaN;
    public static final double kArmIntakeCollisionMaxAngleDegrees = Double.NaN;
    public static final double kIntakeClearanceHeightMeters = Double.NaN;
}
