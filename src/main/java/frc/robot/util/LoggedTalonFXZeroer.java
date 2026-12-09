package frc.robot.util;

import org.littletonrobotics.junction.Logger;

import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.wpilibj.Timer;

public class LoggedTalonFXZeroer {
    private double coreSetpoint;
    private double coreTime;
    private VoltageOut coreRequest;
    private Timer coreTimer;
    private String coreOutput;

    private TalonFX cfgMotor;

    private boolean reqStarted;
    private boolean reqDone;

    public LoggedTalonFXZeroer(
        String inLog, String outLog, boolean FOC, double volts, double time
    ) {
        coreSetpoint = volts;
        coreTime = time;
        coreRequest = new VoltageOut(volts).withEnableFOC(FOC);
        coreTimer = new Timer();
        coreOutput = outLog;

        reqStarted = false;
        reqDone = false;
    }

    public void setZeroing(TalonFX motor) {
        cfgMotor = motor;
        cfgMotor.setControl(coreRequest.withOutput(coreSetpoint));
        coreTimer.stop();
        coreTimer.reset();
        reqStarted = true;
        reqDone = false;
    }
    public void updateZeroing() {
        if (!reqStarted || reqDone || cfgMotor == null) return;

        reqDone = true; // TODO: Zeroing (Also only run the timer while the robot is enabled)

        if (reqDone) {
            cfgMotor.stopMotor();
            coreTimer.stop();
            coreTimer.reset();
            reqStarted = false;
        }
    }
    public boolean getZeroed() {
        return reqDone;
    }

    public void publishLogs() {
        Logger.recordOutput(coreOutput + "/Zero/Running", reqStarted);
        Logger.recordOutput(coreOutput + "/Zero/Done", reqDone);
    }
}
