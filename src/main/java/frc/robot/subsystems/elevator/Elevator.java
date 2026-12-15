package frc.robot.subsystems.elevator;

import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.simulation.ElevatorSim;
import edu.wpi.first.wpilibj.smartdashboard.Mechanism2d;
import edu.wpi.first.wpilibj.smartdashboard.MechanismLigament2d;
import edu.wpi.first.wpilibj.smartdashboard.MechanismRoot2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.RobotConstants;

public class Elevator extends SubsystemBase {
    private static final boolean SIMULATION = RobotBase.isSimulation();

    public enum ElevatorState {
        IDLE,
        MOVING,
        HOLDING
    }

    public enum ElevatorGoal {
        STORE,
        EMPTY_ARM_DEFAULT,
        CORAL_PICKUP,
        CORAL_L1_INTAKE_SIDE,
        CORAL_L1_NON_INTAKE_SIDE,
        CORAL_L2_INTAKE_SIDE,
        CORAL_L2_NON_INTAKE_SIDE,
        CORAL_L3_INTAKE_SIDE,
        CORAL_L3_NON_INTAKE_SIDE,
        CORAL_L4_INTAKE_SIDE,
        CORAL_L4_NON_INTAKE_SIDE,
        ALGAE_INTAKE,
        ALGAE_STORE,
        ALGAE_BETWEEN_L2_L3_INTAKE_SIDE,
        ALGAE_BETWEEN_L2_L3_NON_INTAKE_SIDE,
        ALGAE_BETWEEN_L3_L4_INTAKE_SIDE,
        ALGAE_BETWEEN_L3_L4_NON_INTAKE_SIDE,
        BARGE_INTAKE_SIDE,
        BARGE_NON_INTAKE_SIDE
    }

    private final TalonFX leaderMotor = new TalonFX(
            SIMULATION ? ElevatorConstants.kSimulationLeaderMotorID : ElevatorConstants.DeviceIDs.kLeaderMotorID,
            RobotConstants.MAIN_SYSTEMS_CANBUS);
    private final TalonFX followerMotor = new TalonFX(
            SIMULATION ? ElevatorConstants.kSimulationFollowerMotorID : ElevatorConstants.DeviceIDs.kFollowerMotorID,
            RobotConstants.MAIN_SYSTEMS_CANBUS);

    private final ElevatorSim elevatorSim = new ElevatorSim(
            DCMotor.getKrakenX60Foc(2),
            ElevatorConstants.kGearReduction,
            ElevatorConstants.kSimulationCarriageMassKg,
            Units.inchesToMeters(ElevatorConstants.kPulleyDiameterInches) / 2.0,
            0.0,
            ElevatorConstants.kTotalTravelMeters,
            true,
            ElevatorConstants.kSimulationStartingHeightMeters);
    private final Mechanism2d elevatorMechanism = new Mechanism2d(1.5, 2.2);
    private final MechanismRoot2d baseRoot = elevatorMechanism.getRoot("Elevator Base", 0.4, 0.1);
    private final MechanismLigament2d mast = baseRoot
            .append(new MechanismLigament2d("Mast", ElevatorConstants.kTotalTravelMeters, 90.0));
    private final MechanismRoot2d carriageRoot = elevatorMechanism.getRoot("Carriage", 0.4, 0.1);
    private final MechanismLigament2d carriage = carriageRoot
            .append(new MechanismLigament2d("Carriage", 0.55, 0.0));

    private final MotionMagicVoltage positionRequest = new MotionMagicVoltage(0)
            .withEnableFOC(RobotConstants.ENABLE_FOC);
    private final NeutralOut neutralRequest = new NeutralOut();
    private final TalonFXConfiguration motorConfig = new TalonFXConfiguration();

    private final LoggedNetworkNumber tuneKS = new LoggedNetworkNumber(
            "/Tuning/Elevator/kS", SIMULATION ? ElevatorConstants.kSimulationS : ElevatorConstants.kS);
    private final LoggedNetworkNumber tuneKV = new LoggedNetworkNumber(
            "/Tuning/Elevator/kV", SIMULATION ? ElevatorConstants.kSimulationV : ElevatorConstants.kV);
    private final LoggedNetworkNumber tuneKA = new LoggedNetworkNumber(
            "/Tuning/Elevator/kA", SIMULATION ? ElevatorConstants.kSimulationA : ElevatorConstants.kA);
    private final LoggedNetworkNumber tuneKP = new LoggedNetworkNumber(
            "/Tuning/Elevator/kP", SIMULATION ? ElevatorConstants.kSimulationP : ElevatorConstants.kP);
    private final LoggedNetworkNumber tuneKI = new LoggedNetworkNumber("/Tuning/Elevator/kI", ElevatorConstants.kI);
    private final LoggedNetworkNumber tuneKD = new LoggedNetworkNumber("/Tuning/Elevator/kD", ElevatorConstants.kD);
    private final LoggedNetworkNumber tuneKG = new LoggedNetworkNumber(
            "/Tuning/Elevator/kG", SIMULATION ? ElevatorConstants.kSimulationG : ElevatorConstants.kG);
    private final LoggedNetworkNumber tuneCruiseVelocity = new LoggedNetworkNumber(
            "/Tuning/Elevator/MotionMagicCruiseVelocity",
            SIMULATION ? ElevatorConstants.kSimulationCruiseVelocityRotationsPerSecond
                    : ElevatorConstants.kMotionMagicCruiseVelocity);
    private final LoggedNetworkNumber tuneAcceleration = new LoggedNetworkNumber(
            "/Tuning/Elevator/MotionMagicAcceleration",
            SIMULATION ? ElevatorConstants.kSimulationAccelerationRotationsPerSecondSquared
                    : ElevatorConstants.kMotionMagicAcceleration);
    private final LoggedNetworkNumber tuneJerk = new LoggedNetworkNumber(
            "/Tuning/Elevator/MotionMagicJerk",
            SIMULATION ? ElevatorConstants.kSimulationJerkRotationsPerSecondCubed
                    : ElevatorConstants.kMotionMagicJerk);

    private ElevatorState state = SIMULATION ? ElevatorState.HOLDING : ElevatorState.IDLE;
    private double targetHeightMeters = ElevatorConstants.kStoreHeightMeters;

    public Elevator() {
        configureMotors();
        if (SIMULATION) {
            SmartDashboard.putData("Mechanisms/Elevator", elevatorMechanism);
        }
    }

    private void configureMotors() {
        motorConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        motorConfig.MotorOutput.Inverted = ElevatorConstants.kLeaderInverted;
        motorConfig.Slot0.kS = tuneKS.get();
        motorConfig.Slot0.kV = tuneKV.get();
        motorConfig.Slot0.kA = tuneKA.get();
        motorConfig.Slot0.kP = tuneKP.get();
        motorConfig.Slot0.kI = tuneKI.get();
        motorConfig.Slot0.kD = tuneKD.get();
        motorConfig.Slot0.kG = tuneKG.get();
        motorConfig.Slot0.GravityType = GravityTypeValue.Elevator_Static;
        motorConfig.MotionMagic.MotionMagicCruiseVelocity = tuneCruiseVelocity.get();
        motorConfig.MotionMagic.MotionMagicAcceleration = tuneAcceleration.get();
        motorConfig.MotionMagic.MotionMagicJerk = tuneJerk.get();
        motorConfig.SoftwareLimitSwitch.ReverseSoftLimitThreshold =
                ElevatorConstants.kMinimumMotorPositionRotations;
        motorConfig.SoftwareLimitSwitch.ForwardSoftLimitThreshold =
                ElevatorConstants.kMaximumMotorPositionRotations;
        // Enable the limits after measuring the carriage scale and zero.
        leaderMotor.getConfigurator().apply(motorConfig);

        TalonFXConfiguration followerConfig = new TalonFXConfiguration();
        followerConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        followerMotor.getConfigurator().apply(followerConfig);
        followerMotor.setControl(new Follower(
                leaderMotor.getDeviceID(), ElevatorConstants.kFollowerAlignment));
    }

    /** Requests an elevator height in meters from the retracted position. */
    public void setTargetHeightMeters(double heightMeters) {
        targetHeightMeters = heightMeters;
        state = ElevatorState.MOVING;
    }

    public void moveToGoal(ElevatorGoal goal) {
        switch (goal) {
            case STORE -> setTargetHeightMeters(ElevatorConstants.kStoreHeightMeters);
            case EMPTY_ARM_DEFAULT -> setTargetHeightMeters(ElevatorConstants.kEmptyArmDefaultHeightMeters);
            case CORAL_PICKUP -> setTargetHeightMeters(ElevatorConstants.kCoralPickupHeightMeters);
            case CORAL_L1_INTAKE_SIDE -> setTargetHeightMeters(ElevatorConstants.kCoralL1IntakeSideHeightMeters);
            case CORAL_L1_NON_INTAKE_SIDE ->
                    setTargetHeightMeters(ElevatorConstants.kCoralL1NonIntakeSideHeightMeters);
            case CORAL_L2_INTAKE_SIDE -> setTargetHeightMeters(ElevatorConstants.kCoralL2IntakeSideHeightMeters);
            case CORAL_L2_NON_INTAKE_SIDE ->
                    setTargetHeightMeters(ElevatorConstants.kCoralL2NonIntakeSideHeightMeters);
            case CORAL_L3_INTAKE_SIDE -> setTargetHeightMeters(ElevatorConstants.kCoralL3IntakeSideHeightMeters);
            case CORAL_L3_NON_INTAKE_SIDE ->
                    setTargetHeightMeters(ElevatorConstants.kCoralL3NonIntakeSideHeightMeters);
            case CORAL_L4_INTAKE_SIDE -> setTargetHeightMeters(ElevatorConstants.kCoralL4IntakeSideHeightMeters);
            case CORAL_L4_NON_INTAKE_SIDE ->
                    setTargetHeightMeters(ElevatorConstants.kCoralL4NonIntakeSideHeightMeters);
            case ALGAE_INTAKE -> setTargetHeightMeters(ElevatorConstants.kAlgaeIntakeHeightMeters);
            case ALGAE_STORE -> setTargetHeightMeters(ElevatorConstants.kAlgaeStoreHeightMeters);
            case ALGAE_BETWEEN_L2_L3_INTAKE_SIDE ->
                    setTargetHeightMeters(ElevatorConstants.kAlgaeBetweenL2L3IntakeSideHeightMeters);
            case ALGAE_BETWEEN_L2_L3_NON_INTAKE_SIDE ->
                    setTargetHeightMeters(ElevatorConstants.kAlgaeBetweenL2L3NonIntakeSideHeightMeters);
            case ALGAE_BETWEEN_L3_L4_INTAKE_SIDE ->
                    setTargetHeightMeters(ElevatorConstants.kAlgaeBetweenL3L4IntakeSideHeightMeters);
            case ALGAE_BETWEEN_L3_L4_NON_INTAKE_SIDE ->
                    setTargetHeightMeters(ElevatorConstants.kAlgaeBetweenL3L4NonIntakeSideHeightMeters);
            case BARGE_INTAKE_SIDE -> setTargetHeightMeters(ElevatorConstants.kBargeIntakeSideHeightMeters);
            case BARGE_NON_INTAKE_SIDE -> setTargetHeightMeters(ElevatorConstants.kBargeNonIntakeSideHeightMeters);
        }
    }

    public void holdCurrentPosition() {
        targetHeightMeters = getHeightMeters();
        state = ElevatorState.HOLDING;
    }

    public void stop() {
        state = ElevatorState.IDLE;
    }

    public double getHeightMeters() {
        return leaderMotor.getPosition().getValueAsDouble()
                * ElevatorConstants.kCarriageMetersPerMotorRotation;
    }

    public double getTargetHeightMeters() {
        return targetHeightMeters;
    }

    public double getVelocityMetersPerSecond() {
        return leaderMotor.getVelocity().getValueAsDouble()
                * ElevatorConstants.kCarriageMetersPerMotorRotation;
    }

    public ElevatorState getState() {
        return state;
    }

    public boolean isAtTarget(double toleranceMeters) {
        return Math.abs(targetHeightMeters - getHeightMeters()) <= toleranceMeters;
    }

    @Override
    public void periodic() {
        updateMotionMagicTuning();

        if (state == ElevatorState.MOVING || state == ElevatorState.HOLDING) {
            double targetMotorRotations =
                    targetHeightMeters / ElevatorConstants.kCarriageMetersPerMotorRotation;
            leaderMotor.setControl(positionRequest.withPosition(targetMotorRotations));
        } else {
            leaderMotor.setControl(neutralRequest);
        }

        if (state == ElevatorState.MOVING && isAtTarget(ElevatorConstants.kPositionToleranceMeters)) {
            state = ElevatorState.HOLDING;
        }

        Logger.recordOutput("Elevator/State", state.name());
        Logger.recordOutput("Elevator/HeightMeters", getHeightMeters());
        Logger.recordOutput("Elevator/TargetHeightMeters", targetHeightMeters);
        Logger.recordOutput("Elevator/VelocityMetersPerSecond", getVelocityMetersPerSecond());
        Logger.recordOutput("Elevator/LeaderPositionRotations", leaderMotor.getPosition().getValueAsDouble());
        Logger.recordOutput("Elevator/FollowerPositionRotations", followerMotor.getPosition().getValueAsDouble());
        Logger.recordOutput("Elevator/LeaderSupplyCurrent", leaderMotor.getSupplyCurrent().getValueAsDouble());
        Logger.recordOutput("Elevator/FollowerSupplyCurrent", followerMotor.getSupplyCurrent().getValueAsDouble());
        Logger.recordOutput("Elevator/LeaderVoltage", leaderMotor.getMotorVoltage().getValueAsDouble());
    }

    private void updateMotionMagicTuning() {
        boolean slotChanged = Double.compare(motorConfig.Slot0.kS, tuneKS.get()) != 0
                || Double.compare(motorConfig.Slot0.kV, tuneKV.get()) != 0
                || Double.compare(motorConfig.Slot0.kA, tuneKA.get()) != 0
                || Double.compare(motorConfig.Slot0.kP, tuneKP.get()) != 0
                || Double.compare(motorConfig.Slot0.kI, tuneKI.get()) != 0
                || Double.compare(motorConfig.Slot0.kD, tuneKD.get()) != 0
                || Double.compare(motorConfig.Slot0.kG, tuneKG.get()) != 0;
        if (slotChanged) {
            motorConfig.Slot0.kS = tuneKS.get();
            motorConfig.Slot0.kV = tuneKV.get();
            motorConfig.Slot0.kA = tuneKA.get();
            motorConfig.Slot0.kP = tuneKP.get();
            motorConfig.Slot0.kI = tuneKI.get();
            motorConfig.Slot0.kD = tuneKD.get();
            motorConfig.Slot0.kG = tuneKG.get();
            var status = leaderMotor.getConfigurator().apply(motorConfig.Slot0, 0.050);
            Logger.recordOutput("Elevator/Tuning/Slot0ApplyStatus", status.toString());
        }

        boolean motionMagicChanged = Double.compare(
                        motorConfig.MotionMagic.MotionMagicCruiseVelocity, tuneCruiseVelocity.get()) != 0
                || Double.compare(motorConfig.MotionMagic.MotionMagicAcceleration, tuneAcceleration.get()) != 0
                || Double.compare(motorConfig.MotionMagic.MotionMagicJerk, tuneJerk.get()) != 0;
        if (motionMagicChanged) {
            motorConfig.MotionMagic.MotionMagicCruiseVelocity = tuneCruiseVelocity.get();
            motorConfig.MotionMagic.MotionMagicAcceleration = tuneAcceleration.get();
            motorConfig.MotionMagic.MotionMagicJerk = tuneJerk.get();
            var status = leaderMotor.getConfigurator().apply(motorConfig.MotionMagic, 0.050);
            Logger.recordOutput("Elevator/Tuning/MotionMagicApplyStatus", status.toString());
        }

        Logger.recordOutput("Elevator/MotionMagic/kS", motorConfig.Slot0.kS);
        Logger.recordOutput("Elevator/MotionMagic/kV", motorConfig.Slot0.kV);
        Logger.recordOutput("Elevator/MotionMagic/kA", motorConfig.Slot0.kA);
        Logger.recordOutput("Elevator/MotionMagic/kP", motorConfig.Slot0.kP);
        Logger.recordOutput("Elevator/MotionMagic/kI", motorConfig.Slot0.kI);
        Logger.recordOutput("Elevator/MotionMagic/kD", motorConfig.Slot0.kD);
        Logger.recordOutput("Elevator/MotionMagic/kG", motorConfig.Slot0.kG);
        Logger.recordOutput("Elevator/MotionMagic/CruiseVelocity", motorConfig.MotionMagic.MotionMagicCruiseVelocity);
        Logger.recordOutput("Elevator/MotionMagic/Acceleration", motorConfig.MotionMagic.MotionMagicAcceleration);
        Logger.recordOutput("Elevator/MotionMagic/Jerk", motorConfig.MotionMagic.MotionMagicJerk);
    }

    @Override
    public void simulationPeriodic() {
        var leaderSim = leaderMotor.getSimState();
        var followerSim = followerMotor.getSimState();
        leaderSim.setSupplyVoltage(RobotController.getBatteryVoltage());
        followerSim.setSupplyVoltage(RobotController.getBatteryVoltage());
        leaderSim.setMotorType(com.ctre.phoenix6.sim.TalonFXSimState.MotorType.KrakenX60);
        followerSim.setMotorType(com.ctre.phoenix6.sim.TalonFXSimState.MotorType.KrakenX60);

        elevatorSim.setInputVoltage(leaderSim.getMotorVoltage());
        elevatorSim.update(0.020);

        double motorRotations =
                elevatorSim.getPositionMeters() / ElevatorConstants.kCarriageMetersPerMotorRotation;
        double motorRotationsPerSecond =
                elevatorSim.getVelocityMetersPerSecond() / ElevatorConstants.kCarriageMetersPerMotorRotation;
        leaderSim.setRawRotorPosition(motorRotations);
        leaderSim.setRotorVelocity(motorRotationsPerSecond);
        followerSim.setRawRotorPosition(motorRotations);
        followerSim.setRotorVelocity(motorRotationsPerSecond);

        carriageRoot.setPosition(0.4, 0.1 + elevatorSim.getPositionMeters());
        Logger.recordOutput("Elevator/Simulation/HeightMeters", elevatorSim.getPositionMeters());
        Logger.recordOutput("Elevator/Simulation/VelocityMetersPerSecond", elevatorSim.getVelocityMetersPerSecond());
        Logger.recordOutput("Elevator/Simulation/CurrentAmps", elevatorSim.getCurrentDrawAmps());
    }
}
