package frc.robot.util;

import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.hardware.core.CoreTalonFX;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Celsius;
import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.DegreesPerSecond;
import static edu.wpi.first.units.Units.DegreesPerSecondPerSecond;
import static edu.wpi.first.units.Units.Fahrenheit;
import static edu.wpi.first.units.Units.Volts;

/**
 * WPILib-integrated version of {@link CoreTalonFX}.
 * Also has methods for logging.
 */
public class LoggedTalonFX extends TalonFX {
    // ========== Constructors copied from the Talon FX code ========== //

    /**
     * Constructs a new Talon FX motor controller object.
     * <p>
     * Constructs the device using the default CAN bus for the system
     * (see {@link CANBus#CANBus()}).
     *
     * @param deviceId ID of the device, as configured in Phoenix Tuner
     */
    public LoggedTalonFX(int deviceId) {
        super(deviceId);
    }

    /**
     * Constructs a new Talon FX motor controller object.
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
    public LoggedTalonFX(int deviceId, String canbus) {
        super(deviceId, canbus);
    }
    
    /**
     * Constructs a new Talon FX motor controller object.
     *
     * @param deviceId ID of the device, as configured in Phoenix Tuner
     * @param canbus   The CAN bus this device is on
     */
    public LoggedTalonFX(int deviceId, CANBus canbus) {
        super(deviceId, canbus);
    }

    // ========== Custom logging code ========== //

    public static enum TalonFXLogType {
        MECHANISM_POSITION,
        FLYWHEEL_VELOCITY
    }

    private String loggingPath;
    private TalonFXLogType loggingType;
    private boolean loggingWasVerbose;
    private LoggedNetworkBoolean loggingVerboseToggle;
    public void initLogging(
        String inLog, String outLog,
        TalonFXLogType type, boolean defaultVerbose
    ) {
        loggingPath = outLog;
        loggingType = type;

        loggingWasVerbose = defaultVerbose;
        loggingVerboseToggle = new LoggedNetworkBoolean(inLog + "/Verbose", loggingWasVerbose);
    }

    public void publishLogs() {
        if (loggingPath == null || loggingType == null || loggingVerboseToggle == null) return;

        if (loggingType == TalonFXLogType.MECHANISM_POSITION) {
            Logger.recordOutput(loggingPath + "/Rel Pos", this.getPosition().getValueAsDouble() * 360.0, Degrees);
        } else if (loggingType == TalonFXLogType.FLYWHEEL_VELOCITY) {
            Logger.recordOutput(loggingPath + "/Vel", this.getVelocity().getValueAsDouble() * 360.0, DegreesPerSecond);
        }
        Logger.recordOutput(loggingPath + "/Accel", this.getAcceleration().getValueAsDouble() * 360.0, DegreesPerSecondPerSecond);

        boolean loggingIsVerbose = loggingVerboseToggle.get();
        if (!loggingIsVerbose && loggingWasVerbose) {
            loggingIsVerbose = true;
            loggingVerboseToggle.set(true);
        }
        if (loggingIsVerbose) {
            if (!loggingWasVerbose) loggingWasVerbose = true;
            publishLogsVerbose();
        }
    }
    /** Called automatically. Does not publish non-verbose logs. */
    public void publishLogsVerbose() {
        if (loggingPath == null || loggingType == null || loggingVerboseToggle == null) return;
        
        if (loggingType == TalonFXLogType.MECHANISM_POSITION) {
            Logger.recordOutput(loggingPath + "/Verbose/Vel", this.getVelocity().getValueAsDouble() * 360.0, DegreesPerSecond);
        } else if (loggingType == TalonFXLogType.FLYWHEEL_VELOCITY) {
            Logger.recordOutput(loggingPath + "/Verbose/Rel Pos", this.getPosition().getValueAsDouble() * 360.0, Degrees);
        }

        Logger.recordOutput(loggingPath + "/Verbose/Voltage", this.getMotorVoltage().getValueAsDouble(), Volts);
        Logger.recordOutput(loggingPath + "/Verbose/Current", this.getSupplyCurrent().getValueAsDouble(), Amps);
        double tempC = this.getDeviceTemp().getValueAsDouble();
        Logger.recordOutput(loggingPath + "/Verbose/Temp C", tempC, Celsius);
        Logger.recordOutput(loggingPath + "/Verbose/Temp F", Fahrenheit.convertFrom(tempC, Celsius), Fahrenheit);
    }

    /** Verbose logging latches to true after being set to true once. */
    public boolean isLoggingVerbose() {
        return loggingWasVerbose;
    }
}
