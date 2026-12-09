package frc.robot.subsystems.intake;

import org.littletonrobotics.junction.Logger;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.RobotConstants;

/** Controls intake deployment and intake rollers independently. */
public class Intake extends SubsystemBase {
    public enum DeploymentState {
        IDLE,
        STOWING,
        STOWED,
        DEPLOYING,
        DEPLOYED
    }

    public enum RollerState {
        INTAKING,
        IDLE,
        OUTTAKING
    }

    private final TalonFX deploymentMotor = new TalonFX(
            IntakeConstants.DeviceIDs.kDeploymentMotorID, RobotConstants.MAIN_SYSTEMS_CANBUS);
    private final TalonFX rollerMotor = new TalonFX(
            IntakeConstants.DeviceIDs.kRollerMotorID, RobotConstants.MAIN_SYSTEMS_CANBUS);

    private final MotionMagicVoltage deploymentRequest = new MotionMagicVoltage(0)
            .withEnableFOC(RobotConstants.ENABLE_FOC);
    private final NeutralOut neutralRequest = new NeutralOut();
    private final VoltageOut rollerRequest = new VoltageOut(0)
            .withEnableFOC(RobotConstants.ENABLE_FOC);

    private DeploymentState deploymentState = DeploymentState.IDLE;
    private RollerState rollerState = RollerState.IDLE;
    private double deploymentTargetRotations = 0.0;

    public Intake() {
        configureMotors();
    }

    private void configureMotors() {
        TalonFXConfiguration deploymentConfig = new TalonFXConfiguration();
        deploymentConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        deploymentConfig.Slot0.kP = IntakeConstants.kDeploymentKp;
        deploymentConfig.MotionMagic.MotionMagicCruiseVelocity = IntakeConstants.kDeploymentCruiseVelocity;
        deploymentConfig.MotionMagic.MotionMagicAcceleration = IntakeConstants.kDeploymentAcceleration;
        deploymentConfig.SoftwareLimitSwitch.ReverseSoftLimitThreshold =
                IntakeConstants.kMinimumDeploymentPositionRotations;
        deploymentConfig.SoftwareLimitSwitch.ForwardSoftLimitThreshold =
                IntakeConstants.kMaximumDeploymentPositionRotations;
        // TODO: Enable both soft-limit flags after the deployment range and sensor zero are measured.
        deploymentMotor.getConfigurator().apply(deploymentConfig);

        TalonFXConfiguration rollerConfig = new TalonFXConfiguration();
        rollerConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;
        rollerMotor.getConfigurator().apply(rollerConfig);
    }

    public void deploy() {
        deploymentTargetRotations = IntakeConstants.kDeployedPositionRotations;
        deploymentState = DeploymentState.DEPLOYING;
    }

    public void stow() {
        deploymentTargetRotations = IntakeConstants.kStowedPositionRotations;
        deploymentState = DeploymentState.STOWING;
    }

    public void stopDeployment() {
        deploymentState = DeploymentState.IDLE;
    }

    public void intake() {
        rollerState = RollerState.INTAKING;
    }

    public void outtake() {
        rollerState = RollerState.OUTTAKING;
    }

    public void stopRollers() {
        rollerState = RollerState.IDLE;
    }

    public DeploymentState getDeploymentState() {
        return deploymentState;
    }

    /** True while the intake is deployed or moving between deployed and stowed. */
    public boolean isOutOrMoving() {
        return deploymentState == DeploymentState.DEPLOYING
                || deploymentState == DeploymentState.DEPLOYED
                || deploymentState == DeploymentState.STOWING;
    }

    public RollerState getRollerState() {
        return rollerState;
    }

    @Override
    public void periodic() {
        if (deploymentState != DeploymentState.IDLE) {
            deploymentMotor.setControl(deploymentRequest.withPosition(deploymentTargetRotations));
            if (Math.abs(deploymentMotor.getPosition().getValueAsDouble() - deploymentTargetRotations)
                    < IntakeConstants.kDeploymentToleranceRotations) {
                if (deploymentState == DeploymentState.DEPLOYING) {
                    deploymentState = DeploymentState.DEPLOYED;
                } else if (deploymentState == DeploymentState.STOWING) {
                    deploymentState = DeploymentState.STOWED;
                }
            }
        } else {
            deploymentMotor.setControl(neutralRequest);
        }

        switch (rollerState) {
            case INTAKING -> rollerMotor.setControl(rollerRequest.withOutput(IntakeConstants.kIntakeVoltage));
            case OUTTAKING -> rollerMotor.setControl(rollerRequest.withOutput(IntakeConstants.kOuttakeVoltage));
            case IDLE -> rollerMotor.setControl(neutralRequest);
        }

        Logger.recordOutput("Intake/DeploymentState", deploymentState.name());
        Logger.recordOutput("Intake/DeploymentPositionRotations", deploymentMotor.getPosition().getValueAsDouble());
        Logger.recordOutput("Intake/DeploymentTargetRotations", deploymentTargetRotations);
        Logger.recordOutput("Intake/RollerState", rollerState.name());
        Logger.recordOutput("Intake/RollerVoltage", rollerMotor.getMotorVoltage().getValueAsDouble());
        Logger.recordOutput("Intake/RollerCurrent", rollerMotor.getSupplyCurrent().getValueAsDouble());
    }
}
