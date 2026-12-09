package frc.robot.subsystems.intake;

/** Intake hardware values and motor setpoints. */
public final class IntakeConstants {
    private IntakeConstants() {}

    public static final class DeviceIDs {
        public static final int kDeploymentMotorID = -1; // TODO: Fill in the Reefscape CAN IDs.
        public static final int kRollerMotorID = -1;
    }

    // Deployment motor positions in integrated motor rotations. Set after measuring the mechanism.
    public static final double kStowedPositionRotations = 0.0;
    public static final double kDeployedPositionRotations = 0.0;
    // Placeholder integrated-motor-rotation bounds for the deployment motor.
    public static final double kMinimumDeploymentPositionRotations = 0.0;
    public static final double kMaximumDeploymentPositionRotations = 0.0;
    public static final double kDeploymentKp = 0.0;
    public static final double kDeploymentCruiseVelocity = 0.0;
    public static final double kDeploymentAcceleration = 0.0;
    public static final double kDeploymentToleranceRotations = 0.2;

    // Roller voltages; positive is intake and negative is outtake after checking motor direction.
    public static final double kIntakeVoltage = 0.0;
    public static final double kOuttakeVoltage = 0.0;
}
