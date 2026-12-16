package frc.robot.util;

import java.util.ArrayList;

import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.DynamicMotionMagicVoltage;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;

import static edu.wpi.first.units.Units.Degrees;

/** Automatically configures the Motion Magic constants of motors from logs. */
public class LoggedDynamicMotionMagicVoltage {
    private double coreSetpoint;
    private DynamicMotionMagicVoltage coreRequest;
    private String coreOutput;
    
    private double lastVel;
    private double lastAcc;
    private double lastKs;
    private double lastKv;
    private double lastKa;
    private double lastKp;
    private double lastKi;
    private double lastKd;
    private double lastKg;

    private LoggedNetworkNumber logVel;
    private LoggedNetworkNumber logAcc;
    private LoggedNetworkNumber logKs;
    private LoggedNetworkNumber logKv;
    private LoggedNetworkNumber logKa;
    private LoggedNetworkNumber logKp;
    private LoggedNetworkNumber logKi;
    private LoggedNetworkNumber logKd;
    private LoggedNetworkNumber logKg;

    private LoggedNetworkBoolean logTune;

    private TalonFXConfiguration cfgConfig;
    private GravityTypeValue cfgGravity;
    private TalonFX[] cfgMotors;

    public LoggedDynamicMotionMagicVoltage(
        String inLog, String outLog, boolean FOC, double pos,
        double Vel, double Acc, double Ks, double Kv, double Ka, double Kp, double Ki, double Kd, double Kg
    ) {
        coreSetpoint = pos;
        coreRequest = new DynamicMotionMagicVoltage(pos, Vel, Acc).withEnableFOC(FOC).withSlot(0);
        coreOutput = outLog;
        publishLogs();
        
        lastVel = Vel;
        lastAcc = Acc;
        lastKs = Ks;
        lastKv = Kv;
        lastKa = Ka;
        lastKp = Kp;
        lastKi = Ki;
        lastKd = Kd;
        lastKg = Kg;

        logVel = new LoggedNetworkNumber(inLog + "/Vel", lastVel);
        logAcc = new LoggedNetworkNumber(inLog + "/Acc", lastAcc);
        logKs = new LoggedNetworkNumber(inLog + "/Ks", lastKs);
        logKv = new LoggedNetworkNumber(inLog + "/Kv", lastKv);
        logKa = new LoggedNetworkNumber(inLog + "/Ka", lastKa);
        logKp = new LoggedNetworkNumber(inLog + "/Kp", lastKp);
        logKi = new LoggedNetworkNumber(inLog + "/Ki", lastKi);
        logKd = new LoggedNetworkNumber(inLog + "/Kd", lastKd);
        logKg = new LoggedNetworkNumber(inLog + "/Kg", lastKg);

        logTune = new LoggedNetworkBoolean(inLog + "/Tune Code Vals", false);
    }
    public void applyConfigAndInit(TalonFXConfiguration config, GravityTypeValue gravity, TalonFX... motors) {
        cfgConfig = config;
        cfgGravity = gravity;
        cfgMotors = motors;
        applyConfig();

        if (!isInited) {
            updateList.add(this);
            isInited = true;
        }
    }

    public void applyConfig() {
        if (cfgConfig == null || cfgGravity == null || cfgMotors == null) return;

        cfgConfig.Slot0.kS = lastKs;
        cfgConfig.Slot0.kV = lastKv;
        cfgConfig.Slot0.kA = lastKa;
        cfgConfig.Slot0.kP = lastKp;
        cfgConfig.Slot0.kI = lastKi;
        cfgConfig.Slot0.kD = lastKd;
        cfgConfig.Slot0.kG = lastKg;

        cfgConfig.Slot0.GravityType = cfgGravity;

        for (TalonFX cfgMotor : cfgMotors) cfgMotor.getConfigurator().apply(cfgConfig);
    }
    public void applyConfigIfChanged() {
        double valVel = logVel.get();
        double valAcc = logAcc.get();
        double valKs = logKs.get();
        double valKv = logKv.get();
        double valKa = logKa.get();
        double valKp = logKp.get();
        double valKi = logKi.get();
        double valKd = logKd.get();
        double valKg = logKg.get();
        
        if (
            lastVel != valVel ||
            lastAcc != valAcc
        ) {
            if (logTune.get()) {
                lastVel = valVel;
                lastAcc = valAcc;

                coreRequest.withVelocity(lastVel);
                coreRequest.withAcceleration(lastAcc);
            } else {
                logVel.set(lastVel);
                logAcc.set(lastAcc);
            }
        }
        
        if (
            lastKs != valKs ||
            lastKv != valKv ||
            lastKa != valKa ||
            lastKp != valKp ||
            lastKi != valKi ||
            lastKd != valKd ||
            lastKg != valKg
        ) {
            lastKs = valKs;
            lastKv = valKv;
            lastKa = valKa;
            lastKp = valKp;
            lastKi = valKi;
            lastKd = valKd;
            lastKg = valKg;

            applyConfig();
        }
    }

    public LoggedDynamicMotionMagicVoltage withVel(double vel) {
        if (!logTune.get()) {
            lastVel = vel;
            coreRequest.withVelocity(lastVel);
            logVel.set(lastVel);
        }

        return this;
    }
    public LoggedDynamicMotionMagicVoltage withAcc(double acc) {
        if (!logTune.get()) {
            lastAcc = acc;
            coreRequest.withAcceleration(lastAcc);
            logAcc.set(lastAcc);
        }

        return this;
    }

    /** The first motor in the configured list is the leader, and the second is the follower. */
    public void setFollower(MotorAlignmentValue alignment) {
        if (!isInited || cfgMotors.length < 2) return;
        cfgMotors[1].setControl(new Follower(cfgMotors[0].getDeviceID(), alignment));
    }
    /** Only controls the first motor in the configured list. */
    public void setPos(double pos) {
        if (!isInited || cfgMotors.length < 1) return;
        coreSetpoint = pos;
        cfgMotors[0].setControl(coreRequest.withPosition(coreSetpoint));
    }

    public double getSetpoint() {
        return coreSetpoint;
    }

    public void publishLogs() {
        Logger.recordOutput(coreOutput + "/Set Pos", coreSetpoint * 360.0, Degrees);
    }
    
    private boolean isInited = false;
    // Periodic updating logic, called in: Robot.java -> robotPeriodic()
    private static ArrayList<LoggedDynamicMotionMagicVoltage> updateList = new ArrayList<>();
    public static void updateAll() {
        for (LoggedDynamicMotionMagicVoltage obj : updateList) obj.applyConfigIfChanged();
    }
}
