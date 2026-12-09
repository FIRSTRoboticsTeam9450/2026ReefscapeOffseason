package frc.robot.subsystems.transfer;

/** Transfer motor and cradle beam-break values. */
public final class TransferConstants {
    private TransferConstants() {}

    public static final class DeviceIDs {
        public static final int kTransferMotorID = -1; // TODO: Fill in the Reefscape CAN ID.
        public static final int kCradleBeamBreakDIO = -1; // TODO: Fill in the existing DIO channel.
    }

    // Positive is intended to move coral toward the cradle; check motor direction on the robot.
    public static final double kIntakeVoltage = 0.0;
    public static final double kOuttakeVoltage = 0.0;

    // Set to match the existing beam-break wiring.
    public static final boolean kBeamBreakActiveLow = true;
}
