package frc.robot.subsystems.endeffector;

import org.littletonrobotics.junction.Logger;

import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.RobotConstants;

/** Controls coral and algae rollers independently from arm rotation. */
public class EndEffector extends SubsystemBase {
    public enum EndEffectorState {
        IDLE,
        INTAKING_CORAL,
        HOLDING_CORAL,
        INTAKING_ALGAE,
        HOLDING_ALGAE,
        OUTTAKING_CORAL,
        OUTTAKING_ALGAE,
        FAULTED
    }

    private final TalonFX[] motors = createMotors();
    private final VoltageOut voltageRequest = new VoltageOut(0)
            .withEnableFOC(RobotConstants.ENABLE_FOC);

    private EndEffectorState state = EndEffectorState.IDLE;

    private TalonFX[] createMotors() {
        int[] motorIDs = EndEffectorConstants.DeviceIDs.kMotorIDs;
        TalonFX[] createdMotors = new TalonFX[motorIDs.length];
        for (int i = 0; i < motorIDs.length; i++) {
            createdMotors[i] = new TalonFX(motorIDs[i], RobotConstants.MAIN_SYSTEMS_CANBUS);
        }
        return createdMotors;
    }

    public void intakeCoral() {
        state = EndEffectorState.INTAKING_CORAL;
    }

    public void intakeAlgae() {
        state = EndEffectorState.INTAKING_ALGAE;
    }

    public void holdCoral() {
        state = EndEffectorState.HOLDING_CORAL;
    }

    public void holdAlgae() {
        state = EndEffectorState.HOLDING_ALGAE;
    }

    public void outtakeCoral() {
        state = EndEffectorState.OUTTAKING_CORAL;
    }

    public void outtakeAlgae() {
        state = EndEffectorState.OUTTAKING_ALGAE;
    }

    public void stop() {
        state = EndEffectorState.IDLE;
    }

    public void setState(EndEffectorState newState) {
        state = newState;
    }

    public EndEffectorState getState() {
        return state;
    }

    public double getMotorCurrent() {
        return motors.length == 0 ? 0.0 : motors[0].getSupplyCurrent().getValueAsDouble();
    }

    public double getMotorVelocity() {
        return motors.length == 0 ? 0.0 : motors[0].getVelocity().getValueAsDouble();
    }

    /** Returns a provisional current-and-velocity estimate, not proof of possession. */
    public boolean isGamePiecePossiblyHeld() {
        double currentThreshold = EndEffectorConstants.kPossiblePieceCurrentAmps;
        double velocityThreshold = EndEffectorConstants.kPossiblePieceMaxVelocityRotationsPerSecond;
        if (!Double.isFinite(currentThreshold) || !Double.isFinite(velocityThreshold)) {
            return false;
        }
        return getMotorCurrent() >= currentThreshold
                && Math.abs(getMotorVelocity()) <= velocityThreshold;
    }

    private double getRequestedVoltage() {
        return switch (state) {
            case INTAKING_CORAL -> EndEffectorConstants.kCoralIntakeVoltage;
            case HOLDING_CORAL -> EndEffectorConstants.kCoralHoldVoltage;
            case INTAKING_ALGAE -> EndEffectorConstants.kAlgaeIntakeVoltage;
            case HOLDING_ALGAE -> EndEffectorConstants.kAlgaeHoldVoltage;
            case OUTTAKING_CORAL -> EndEffectorConstants.kCoralOuttakeVoltage;
            case OUTTAKING_ALGAE -> EndEffectorConstants.kAlgaeOuttakeVoltage;
            case IDLE, FAULTED -> 0.0;
        };
    }

    @Override
    public void periodic() {
        if (state == EndEffectorState.INTAKING_CORAL && isGamePiecePossiblyHeld()) {
            state = EndEffectorState.HOLDING_CORAL;
        } else if (state == EndEffectorState.INTAKING_ALGAE && isGamePiecePossiblyHeld()) {
            state = EndEffectorState.HOLDING_ALGAE;
        }

        double requestedVoltage = getRequestedVoltage();
        for (TalonFX motor : motors) {
            motor.setControl(voltageRequest.withOutput(requestedVoltage));
        }

        Logger.recordOutput("EndEffector/State", state.name());
        Logger.recordOutput("EndEffector/RequestedVoltage", requestedVoltage);
        Logger.recordOutput("EndEffector/MotorCurrent", getMotorCurrent());
        Logger.recordOutput("EndEffector/MotorVelocity", getMotorVelocity());
        Logger.recordOutput("EndEffector/PossiblyHasGamePiece", isGamePiecePossiblyHeld());
    }
}
