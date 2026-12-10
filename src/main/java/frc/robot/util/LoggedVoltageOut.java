package frc.robot.util;

import org.littletonrobotics.junction.Logger;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;

import static edu.wpi.first.units.Units.Volts;

public class LoggedVoltageOut {
    private double coreSetpoint;
    private VoltageOut coreRequest;
    private String coreOutput;
    
    private TalonFXConfiguration cfgConfig;
    private TalonFX[] cfgMotors;

    public LoggedVoltageOut(
        String inLog, String outLog, boolean FOC, double volts
    ) {
        coreSetpoint = volts;
        coreRequest = new VoltageOut(coreSetpoint).withEnableFOC(FOC);
        coreOutput = outLog;
    }
    public void applyConfigAndInit(TalonFXConfiguration config, TalonFX... motors) {
        cfgConfig = config;
        cfgMotors = motors;
        applyConfig();
        
        if (!isInited) {
            isInited = true;
        }
    }

    public void applyConfig() {
        if (cfgConfig == null || cfgMotors == null) return;

        for (TalonFX cfgMotor : cfgMotors) cfgMotor.getConfigurator().apply(cfgConfig);
    }

    /** The first motor in the configured list is the leader, and the second is the follower. */
    public void setFollower(MotorAlignmentValue alignment) {
        if (!isInited || cfgMotors.length < 2) return;
        cfgMotors[1].setControl(new Follower(cfgMotors[0].getDeviceID(), alignment));
    }
    /** Only controls the first motor in the configured list. */
    public void setVolts(double volts) {
        if (!isInited || cfgMotors.length < 1) return;
        coreSetpoint = volts;
        cfgMotors[0].setControl(coreRequest.withOutput(coreSetpoint));
    }

    public void publishLogs() {
        Logger.recordOutput(coreOutput + "/Set Volts", coreSetpoint, Volts);
    }
    
    private boolean isInited = false;
}
