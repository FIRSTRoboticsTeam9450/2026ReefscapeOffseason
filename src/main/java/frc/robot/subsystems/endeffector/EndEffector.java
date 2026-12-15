package frc.robot.subsystems.endeffector;

import org.littletonrobotics.junction.Logger;

import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import edu.wpi.first.wpilibj.smartdashboard.Mechanism2d;
import edu.wpi.first.wpilibj.smartdashboard.MechanismLigament2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.RobotConstants;

public class EndEffector extends SubsystemBase {
    private static final boolean SIMULATION = RobotBase.isSimulation();

    public enum EndEffectorState {
        IDLE,
        INTAKING_CORAL,
        HOLDING_CORAL,
        INTAKING_ALGAE,
        HOLDING_ALGAE,
        OUTTAKING_CORAL,
        OUTTAKING_ALGAE
    }

    private final TalonFX motor = new TalonFX(
            SIMULATION ? EndEffectorConstants.kSimulationMotorID : EndEffectorConstants.DeviceIDs.kMotorID,
            RobotConstants.MAIN_SYSTEMS_CANBUS);
    private final VoltageOut voltageRequest = new VoltageOut(0)
            .withEnableFOC(RobotConstants.ENABLE_FOC);
    private final DCMotor simMotor = DCMotor.getKrakenX60Foc(1);
    private final DCMotorSim endEffectorSim = new DCMotorSim(
            LinearSystemId.createDCMotorSystem(
                    simMotor,
                    EndEffectorConstants.kSimulationMomentOfInertiaKgMetersSquared,
                    EndEffectorConstants.kSimulationGearReduction),
            simMotor);
    private final Mechanism2d endEffectorMechanism = new Mechanism2d(1.0, 1.0);
    private final MechanismLigament2d roller = endEffectorMechanism
            .getRoot("End Effector", 0.5, 0.5)
            .append(new MechanismLigament2d("Roller", 0.35, 0.0));

    private EndEffectorState state = EndEffectorState.IDLE;

    public EndEffector() {
        if (SIMULATION) {
            SmartDashboard.putData("Mechanisms/End Effector", endEffectorMechanism);
        }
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

    public EndEffectorState getState() {
        return state;
    }

    public double getMotorCurrent() {
        return motor.getSupplyCurrent().getValueAsDouble();
    }

    public double getMotorVelocity() {
        return motor.getVelocity().getValueAsDouble();
    }

    private double getRequestedVoltage() {
        return switch (state) {
            case INTAKING_CORAL -> EndEffectorConstants.kCoralIntakeVoltage;
            case HOLDING_CORAL -> EndEffectorConstants.kCoralHoldVoltage;
            case INTAKING_ALGAE -> EndEffectorConstants.kAlgaeIntakeVoltage;
            case HOLDING_ALGAE -> EndEffectorConstants.kAlgaeHoldVoltage;
            case OUTTAKING_CORAL -> EndEffectorConstants.kCoralOuttakeVoltage;
            case OUTTAKING_ALGAE -> EndEffectorConstants.kAlgaeOuttakeVoltage;
            case IDLE -> 0.0;
        };
    }

    @Override
    public void periodic() {
        double requestedVoltage = getRequestedVoltage();
        motor.setControl(voltageRequest.withOutput(requestedVoltage));

        Logger.recordOutput("EndEffector/State", state.name());
        Logger.recordOutput("EndEffector/RequestedVoltage", requestedVoltage);
        Logger.recordOutput("EndEffector/MotorCurrent", getMotorCurrent());
        Logger.recordOutput("EndEffector/MotorVelocity", getMotorVelocity());
    }

    @Override
    public void simulationPeriodic() {
        var motorSim = motor.getSimState();
        motorSim.setSupplyVoltage(RobotController.getBatteryVoltage());
        motorSim.setMotorType(com.ctre.phoenix6.sim.TalonFXSimState.MotorType.KrakenX60);

        double simulationVoltage = switch (state) {
            case INTAKING_CORAL, INTAKING_ALGAE -> EndEffectorConstants.kSimulationIntakeVoltage;
            case OUTTAKING_CORAL, OUTTAKING_ALGAE -> EndEffectorConstants.kSimulationOuttakeVoltage;
            case IDLE, HOLDING_CORAL, HOLDING_ALGAE -> 0.0;
        };
        motor.setControl(voltageRequest.withOutput(simulationVoltage));

        endEffectorSim.setInputVoltage(motorSim.getMotorVoltage());
        endEffectorSim.update(0.020);

        motorSim.setRawRotorPosition(
                endEffectorSim.getAngularPositionRotations() * EndEffectorConstants.kSimulationGearReduction);
        motorSim.setRotorVelocity(
                endEffectorSim.getAngularVelocityRadPerSec() / (2.0 * Math.PI)
                        * EndEffectorConstants.kSimulationGearReduction);
        roller.setAngle(Rotation2d.fromRadians(endEffectorSim.getAngularPositionRad()));

        Logger.recordOutput("EndEffector/Simulation/VelocityRPM", endEffectorSim.getAngularVelocityRPM());
        Logger.recordOutput("EndEffector/Simulation/CurrentAmps", endEffectorSim.getCurrentDrawAmps());
        Logger.recordOutput("EndEffector/Simulation/RequestedVoltage", simulationVoltage);
    }
}
