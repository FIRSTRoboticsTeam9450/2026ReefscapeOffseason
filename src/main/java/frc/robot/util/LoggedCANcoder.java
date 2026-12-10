package frc.robot.util;

import org.littletonrobotics.junction.Logger;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.hardware.CANcoder;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.DegreesPerSecond;

public class LoggedCANcoder extends CANcoder {
    // ========== Constructors copied from the CANcoder code ========== //

    /**
     * Constructs a new CANcoder object.
     * <p>
     * Constructs the device using the default CAN bus for the system
     * (see {@link CANBus#CANBus()}).
     *
     * @param deviceId ID of the device, as configured in Phoenix Tuner
     */
    public LoggedCANcoder(int deviceId) {
        super(deviceId);
    }

    /**
     * Constructs a new CANcoder object.
     *
     * @param deviceId ID of the device, as configured in Phoenix Tuner
     * @param canbus   Name of the CAN bus this device is on. Possible CAN bus
     *                 strings are:
     *                 <ul>
     *                   <li>"rio" for the native roboRIO CAN bus
     *                   <li>CANivore name or serial number
     *                   <li>SocketCAN interface (non-FRC Linux only)
     *                   <li>"*" for any CANivore seen by the program
     *                   <li>empty string (default) to select the default for the
     *                       system:
     *                   <ul>
     *                     <li>"rio" on roboRIO
     *                     <li>"can0" on Linux
     *                     <li>"*" on Windows
     *                   </ul>
     *                 </ul>
     *
     * @deprecated Constructing devices with a CAN bus string is deprecated for removal
     * in the 2027 season. Construct devices using a {@link CANBus} instance instead.
     */
    @Deprecated(since = "2026", forRemoval = true)
    public LoggedCANcoder(int deviceId, String canbus) {
        super(deviceId, canbus);
    }

    /**
     * Constructs a new CANcoder object.
     *
     * @param deviceId ID of the device, as configured in Phoenix Tuner
     * @param canbus   The CAN bus this device is on
     */
    public LoggedCANcoder(int deviceId, CANBus canbus) {
        super(deviceId, canbus);
    }

    // ========== Custom logging code ========== //

    private String loggingPath;
    public void initLogging(
        String inLog, String outLog
    ) {
        loggingPath = outLog;
    }

    public void publishLogs() {
        if (loggingPath == null) return;

        Logger.recordOutput(loggingPath + "/Rel Pos", this.getPosition().getValueAsDouble() * 360.0, Degrees);
        Logger.recordOutput(loggingPath + "/Abs Pos", this.getAbsolutePosition().getValueAsDouble() * 360.0, Degrees);
        Logger.recordOutput(loggingPath + "/Vel", this.getVelocity().getValueAsDouble() * 360.0, DegreesPerSecond);
    }
}
