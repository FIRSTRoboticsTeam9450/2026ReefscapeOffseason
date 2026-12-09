package frc.robot.subsystems.transfer;

import org.littletonrobotics.junction.Logger;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.RobotConstants;

/** Runs coral through the transfer and reads the existing cradle beam break. */
public class Transfer extends SubsystemBase {
    public enum TransferState {
        INTAKING,
        IDLE,
        OUTTAKING
    }

    private final TalonFX transferMotor = new TalonFX(
            TransferConstants.DeviceIDs.kTransferMotorID, RobotConstants.MAIN_SYSTEMS_CANBUS);
    private final DigitalInput cradleBeamBreak = TransferConstants.DeviceIDs.kCradleBeamBreakDIO >= 0
            ? new DigitalInput(TransferConstants.DeviceIDs.kCradleBeamBreakDIO)
            : null;

    private final VoltageOut voltageRequest = new VoltageOut(0)
            .withEnableFOC(RobotConstants.ENABLE_FOC);
    private final NeutralOut neutralRequest = new NeutralOut();

    private TransferState state = TransferState.IDLE;

    public Transfer() {
        TalonFXConfiguration motorConfig = new TalonFXConfiguration();
        motorConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;
        transferMotor.getConfigurator().apply(motorConfig);
    }

    public void intake() {
        state = TransferState.INTAKING;
    }

    public void outtake() {
        state = TransferState.OUTTAKING;
    }

    public void stop() {
        state = TransferState.IDLE;
    }

    public TransferState getState() {
        return state;
    }

    /** True when the cradle beam break reports coral present. */
    public boolean isCoralInCradle() {
        if (cradleBeamBreak == null) {
            return false;
        }
        boolean rawInput = cradleBeamBreak.get();
        return TransferConstants.kBeamBreakActiveLow ? !rawInput : rawInput;
    }

    @Override
    public void periodic() {
        switch (state) {
            case INTAKING -> transferMotor.setControl(
                    voltageRequest.withOutput(TransferConstants.kIntakeVoltage));
            case OUTTAKING -> transferMotor.setControl(
                    voltageRequest.withOutput(TransferConstants.kOuttakeVoltage));
            case IDLE -> transferMotor.setControl(neutralRequest);
        }

        Logger.recordOutput("Transfer/State", state.name());
        Logger.recordOutput("Transfer/MotorVoltage", transferMotor.getMotorVoltage().getValueAsDouble());
        Logger.recordOutput("Transfer/MotorCurrent", transferMotor.getSupplyCurrent().getValueAsDouble());
        Logger.recordOutput("Transfer/CradleBeamBreakRaw", cradleBeamBreak != null && cradleBeamBreak.get());
        Logger.recordOutput("Transfer/CoralInCradle", isCoralInCradle());
    }
}
