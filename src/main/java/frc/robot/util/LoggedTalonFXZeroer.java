package frc.robot.util;

import org.littletonrobotics.junction.Logger;

import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;

public class LoggedTalonFXZeroer {
    private double coreTime;
    private VoltageOut coreRequest;
    private Timer coreTimer;
    private String coreOutput;

    private TalonFX cfgMotor;

    private boolean reqRunning;
    private boolean reqDone;
    private boolean reqReset;

    public LoggedTalonFXZeroer(
        String inLog, String outLog, boolean FOC, double volts,
        double time
    ) {
        coreTime = time;
        coreRequest = new VoltageOut(volts).withEnableFOC(FOC);
        coreTimer = new Timer();
        coreOutput = outLog;

        reqRunning = false;
        reqDone = false;
        reqReset = false;
    }

    /** This should only be used on one motor at a time (but followers work fine). */
    public void setZeroing(TalonFX motor) {
        cfgMotor = motor;
        cfgMotor.setControl(coreRequest);

        coreTimer.restart();

        reqRunning = true;
        reqDone = false;
        reqReset = false;
    }
    /** This should be called periodically while zeroing, including while the robot is disabled. Returns if the zeroing is done. Once finished, the motor(s) stop automatically. */
    public boolean updateZeroing() {
        if (!reqRunning || cfgMotor == null) return false;
        else if (reqDone) return true;

        if (DriverStation.isDisabled()) reqReset = true;
        else {
            if (reqReset) {
                coreTimer.reset();
                reqReset = false;
            }

            if (coreTimer.get() >= coreTime && Math.abs(cfgMotor.getVelocity().getValueAsDouble()) < 0.05) {
                cfgMotor.stopMotor();
                coreTimer.stop();

                reqRunning = false;
                reqDone = true;
            }
        }
        
        return reqDone;
    }
    public boolean getZeroed() {
        return reqDone;
    }

    public void publishLogs() {
        Logger.recordOutput(coreOutput + "/Zero/Running", reqRunning);
        Logger.recordOutput(coreOutput + "/Zero/Done", reqDone);
    }
}
