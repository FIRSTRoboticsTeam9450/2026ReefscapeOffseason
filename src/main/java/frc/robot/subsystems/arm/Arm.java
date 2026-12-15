package frc.robot.subsystems.arm;

import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;
import edu.wpi.first.wpilibj.smartdashboard.Mechanism2d;
import edu.wpi.first.wpilibj.smartdashboard.MechanismLigament2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.RobotConstants;

public class Arm extends SubsystemBase {
    private static final boolean SIMULATION = RobotBase.isSimulation();

    public enum ArmState {
        IDLE,
        MOVING,
        HOLDING
    }

    public enum ArmGoal {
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

    private final TalonFX armMotor = new TalonFX(
            SIMULATION ? ArmConstants.kSimulationArmMotorID : ArmConstants.DeviceIDs.kArmMotorID,
            RobotConstants.MAIN_SYSTEMS_CANBUS);
    private final TalonFX armFollower = ArmConstants.DeviceIDs.kArmFollowerID >= 0
            ? new TalonFX(SIMULATION ? ArmConstants.kSimulationArmFollowerID : ArmConstants.DeviceIDs.kArmFollowerID,
                    RobotConstants.MAIN_SYSTEMS_CANBUS)
            : null;
    private final CANcoder armCANcoder = new CANcoder(
            SIMULATION ? ArmConstants.kSimulationCANcoderID : ArmConstants.DeviceIDs.kArmCANcoderID,
            RobotConstants.MAIN_SYSTEMS_CANBUS);

    private final SingleJointedArmSim armSim = new SingleJointedArmSim(
            DCMotor.getKrakenX60Foc(ArmConstants.DeviceIDs.kArmFollowerID >= 0 ? 2 : 1),
            ArmConstants.kSimulationMotorRotationsPerArmRotation,
            SingleJointedArmSim.estimateMOI(
                    ArmConstants.kSimulationArmLengthMeters, ArmConstants.kSimulationArmMassKg),
            ArmConstants.kSimulationArmLengthMeters,
            Math.toRadians(ArmConstants.kSimulationMinimumAngleDegrees),
            Math.toRadians(ArmConstants.kSimulationMaximumAngleDegrees),
            true,
            Math.toRadians(ArmConstants.kSimulationStartingAngleDegrees));
    private final Mechanism2d armMechanism = new Mechanism2d(1.5, 1.5);
    private final MechanismLigament2d armLigament = armMechanism
            .getRoot("Arm Pivot", 0.75, 0.75)
            .append(new MechanismLigament2d("Arm", ArmConstants.kSimulationArmLengthMeters, 0.0));

    private final MotionMagicVoltage positionRequest = new MotionMagicVoltage(0)
            .withEnableFOC(RobotConstants.ENABLE_FOC);
    private final NeutralOut neutralRequest = new NeutralOut();
    private final TalonFXConfiguration motorConfig = new TalonFXConfiguration();

    private final LoggedNetworkNumber tuneKS = new LoggedNetworkNumber(
            "/Tuning/Arm/kS", SIMULATION ? ArmConstants.kSimulationS : ArmConstants.kS);
    private final LoggedNetworkNumber tuneKV = new LoggedNetworkNumber(
            "/Tuning/Arm/kV", SIMULATION ? ArmConstants.kSimulationV : ArmConstants.kV);
    private final LoggedNetworkNumber tuneKA = new LoggedNetworkNumber(
            "/Tuning/Arm/kA", SIMULATION ? ArmConstants.kSimulationA : ArmConstants.kA);
    private final LoggedNetworkNumber tuneKP = new LoggedNetworkNumber(
            "/Tuning/Arm/kP", SIMULATION ? ArmConstants.kSimulationP : ArmConstants.kP);
    private final LoggedNetworkNumber tuneKI = new LoggedNetworkNumber("/Tuning/Arm/kI", ArmConstants.kI);
    private final LoggedNetworkNumber tuneKD = new LoggedNetworkNumber("/Tuning/Arm/kD", ArmConstants.kD);
    private final LoggedNetworkNumber tuneKG = new LoggedNetworkNumber(
            "/Tuning/Arm/kG", SIMULATION ? ArmConstants.kSimulationG : ArmConstants.kG);
    private final LoggedNetworkNumber tuneGravityOffset = new LoggedNetworkNumber(
            "/Tuning/Arm/GravityArmPositionOffset", ArmConstants.kGravityArmPositionOffset);
    private final LoggedNetworkNumber tuneCruiseVelocity = new LoggedNetworkNumber(
            "/Tuning/Arm/MotionMagicCruiseVelocity",
            SIMULATION ? ArmConstants.kSimulationCruiseVelocityRotationsPerSecond
                    : ArmConstants.kMotionMagicCruiseVelocity);
    private final LoggedNetworkNumber tuneAcceleration = new LoggedNetworkNumber(
            "/Tuning/Arm/MotionMagicAcceleration",
            SIMULATION ? ArmConstants.kSimulationAccelerationRotationsPerSecondSquared
                    : ArmConstants.kMotionMagicAcceleration);
    private final LoggedNetworkNumber tuneJerk = new LoggedNetworkNumber(
            "/Tuning/Arm/MotionMagicJerk",
            SIMULATION ? ArmConstants.kSimulationJerkRotationsPerSecondCubed
                    : ArmConstants.kMotionMagicJerk);

    private ArmState state = SIMULATION ? ArmState.HOLDING : ArmState.IDLE;
    private double targetAngleDegrees = ArmConstants.kSimulationStartingAngleDegrees;
    private ArmGoal requestedGoal;

    public Arm() {
        configureArm();
        if (SIMULATION) {
            SmartDashboard.putData("Mechanisms/Arm", armMechanism);
        }
    }

    private void configureArm() {
        CANcoderConfiguration encoderConfig = new CANcoderConfiguration();
        encoderConfig.MagnetSensor.MagnetOffset = ArmConstants.kCANcoderMagnetOffsetRotations;
        encoderConfig.MagnetSensor.SensorDirection = ArmConstants.kCANcoderClockwisePositive
                ? SensorDirectionValue.Clockwise_Positive
                : SensorDirectionValue.CounterClockwise_Positive;
        armCANcoder.getConfigurator().apply(encoderConfig);

        motorConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        motorConfig.MotorOutput.Inverted = ArmConstants.kArmMotorInverted;
        motorConfig.Feedback.FeedbackRemoteSensorID = SIMULATION
                ? ArmConstants.kSimulationCANcoderID
                : ArmConstants.DeviceIDs.kArmCANcoderID;
        motorConfig.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.RemoteCANcoder;
        motorConfig.Feedback.SensorToMechanismRatio = SIMULATION
                ? ArmConstants.kSimulationCANcoderRotationsPerArmRotation
                : ArmConstants.getCANcoderRotationsPerArmRotation();
        motorConfig.Slot0.kS = tuneKS.get();
        motorConfig.Slot0.kV = tuneKV.get();
        motorConfig.Slot0.kA = tuneKA.get();
        motorConfig.Slot0.kP = tuneKP.get();
        motorConfig.Slot0.kI = tuneKI.get();
        motorConfig.Slot0.kD = tuneKD.get();
        motorConfig.Slot0.kG = tuneKG.get();
        motorConfig.Slot0.GravityArmPositionOffset = tuneGravityOffset.get();
        motorConfig.Slot0.GravityType = GravityTypeValue.Arm_Cosine;
        motorConfig.MotionMagic.MotionMagicCruiseVelocity = tuneCruiseVelocity.get();
        motorConfig.MotionMagic.MotionMagicAcceleration = tuneAcceleration.get();
        motorConfig.MotionMagic.MotionMagicJerk = tuneJerk.get();
        motorConfig.SoftwareLimitSwitch.ReverseSoftLimitThreshold =
                ArmConstants.kMinimumArmPositionRotations;
        motorConfig.SoftwareLimitSwitch.ForwardSoftLimitThreshold =
                ArmConstants.kMaximumArmPositionRotations;
        // Enable the limits after measuring the CANcoder scale, offset, and arm range.
        armMotor.getConfigurator().apply(motorConfig);

        if (armFollower != null) {
            TalonFXConfiguration followerConfig = new TalonFXConfiguration();
            followerConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
            armFollower.getConfigurator().apply(followerConfig);
            armFollower.setControl(new Follower(armMotor.getDeviceID(), ArmConstants.kFollowerAlignment));
        }
    }

    /** Requests an arm angle in degrees. */
    public void setTargetAngleDegrees(double angleDegrees) {
        targetAngleDegrees = angleDegrees;
        requestedGoal = null;
        state = ArmState.MOVING;
    }

    public void moveToGoal(ArmGoal goal) {
        requestedGoal = goal;
        targetAngleDegrees = switch (goal) {
            case EMPTY_ARM_DEFAULT -> ArmConstants.kEmptyArmDefaultAngleDegrees;
            case CORAL_PICKUP -> ArmConstants.kCoralPickupAngleDegrees;
            case CORAL_L1_INTAKE_SIDE -> ArmConstants.kCoralL1IntakeSideAngleDegrees;
            case CORAL_L1_NON_INTAKE_SIDE -> ArmConstants.kCoralL1NonIntakeSideAngleDegrees;
            case CORAL_L2_INTAKE_SIDE -> ArmConstants.kCoralL2IntakeSideAngleDegrees;
            case CORAL_L2_NON_INTAKE_SIDE -> ArmConstants.kCoralL2NonIntakeSideAngleDegrees;
            case CORAL_L3_INTAKE_SIDE -> ArmConstants.kCoralL3IntakeSideAngleDegrees;
            case CORAL_L3_NON_INTAKE_SIDE -> ArmConstants.kCoralL3NonIntakeSideAngleDegrees;
            case CORAL_L4_INTAKE_SIDE -> ArmConstants.kCoralL4IntakeSideAngleDegrees;
            case CORAL_L4_NON_INTAKE_SIDE -> ArmConstants.kCoralL4NonIntakeSideAngleDegrees;
            case ALGAE_INTAKE -> ArmConstants.kAlgaeIntakeAngleDegrees;
            case ALGAE_STORE -> ArmConstants.kAlgaeStoreAngleDegrees;
            case ALGAE_BETWEEN_L2_L3_INTAKE_SIDE -> ArmConstants.kAlgaeBetweenL2L3IntakeSideAngleDegrees;
            case ALGAE_BETWEEN_L2_L3_NON_INTAKE_SIDE ->
                    ArmConstants.kAlgaeBetweenL2L3NonIntakeSideAngleDegrees;
            case ALGAE_BETWEEN_L3_L4_INTAKE_SIDE -> ArmConstants.kAlgaeBetweenL3L4IntakeSideAngleDegrees;
            case ALGAE_BETWEEN_L3_L4_NON_INTAKE_SIDE ->
                    ArmConstants.kAlgaeBetweenL3L4NonIntakeSideAngleDegrees;
            case BARGE_INTAKE_SIDE -> ArmConstants.kBargeIntakeSideAngleDegrees;
            case BARGE_NON_INTAKE_SIDE -> ArmConstants.kBargeNonIntakeSideAngleDegrees;
        };
        state = ArmState.MOVING;
    }

    public void holdCurrentPosition() {
        targetAngleDegrees = getAngleDegrees();
        state = ArmState.HOLDING;
    }

    public void stop() {
        state = ArmState.IDLE;
    }

    public double getAngleDegrees() {
        return armMotor.getPosition().getValueAsDouble() * 360.0;
    }

    public double getTargetAngleDegrees() {
        return targetAngleDegrees;
    }

    public ArmState getState() {
        return state;
    }

    public boolean isAtTarget(double toleranceDegrees) {
        return Math.abs(targetAngleDegrees - getAngleDegrees()) <= toleranceDegrees;
    }

    @Override
    public void periodic() {
        updateMotionMagicTuning();

        if (state == ArmState.MOVING || state == ArmState.HOLDING) {
            armMotor.setControl(positionRequest.withPosition(targetAngleDegrees / 360.0));
            if (state == ArmState.MOVING && isAtTarget(ArmConstants.kPositionToleranceDegrees)) {
                state = ArmState.HOLDING;
            }
        } else {
            armMotor.setControl(neutralRequest);
        }

        Logger.recordOutput("Arm/State", state.name());
        Logger.recordOutput("Arm/Goal", requestedGoal == null ? "MANUAL" : requestedGoal.name());
        Logger.recordOutput("Arm/AngleDegrees", getAngleDegrees());
        Logger.recordOutput("Arm/TargetAngleDegrees", targetAngleDegrees);
        Logger.recordOutput("Arm/MotorVoltage", armMotor.getMotorVoltage().getValueAsDouble());
        Logger.recordOutput("Arm/MotorCurrent", armMotor.getSupplyCurrent().getValueAsDouble());
        Logger.recordOutput("Arm/CANcoderPosition", armCANcoder.getPosition().getValueAsDouble());
    }

    private void updateMotionMagicTuning() {
        boolean slotChanged = Double.compare(motorConfig.Slot0.kS, tuneKS.get()) != 0
                || Double.compare(motorConfig.Slot0.kV, tuneKV.get()) != 0
                || Double.compare(motorConfig.Slot0.kA, tuneKA.get()) != 0
                || Double.compare(motorConfig.Slot0.kP, tuneKP.get()) != 0
                || Double.compare(motorConfig.Slot0.kI, tuneKI.get()) != 0
                || Double.compare(motorConfig.Slot0.kD, tuneKD.get()) != 0
                || Double.compare(motorConfig.Slot0.kG, tuneKG.get()) != 0
                || Double.compare(motorConfig.Slot0.GravityArmPositionOffset, tuneGravityOffset.get()) != 0;
        if (slotChanged) {
            motorConfig.Slot0.kS = tuneKS.get();
            motorConfig.Slot0.kV = tuneKV.get();
            motorConfig.Slot0.kA = tuneKA.get();
            motorConfig.Slot0.kP = tuneKP.get();
            motorConfig.Slot0.kI = tuneKI.get();
            motorConfig.Slot0.kD = tuneKD.get();
            motorConfig.Slot0.kG = tuneKG.get();
            motorConfig.Slot0.GravityArmPositionOffset = tuneGravityOffset.get();
            var status = armMotor.getConfigurator().apply(motorConfig.Slot0, 0.050);
            Logger.recordOutput("Arm/Tuning/Slot0ApplyStatus", status.toString());
        }

        boolean motionMagicChanged = Double.compare(
                        motorConfig.MotionMagic.MotionMagicCruiseVelocity, tuneCruiseVelocity.get()) != 0
                || Double.compare(motorConfig.MotionMagic.MotionMagicAcceleration, tuneAcceleration.get()) != 0
                || Double.compare(motorConfig.MotionMagic.MotionMagicJerk, tuneJerk.get()) != 0;
        if (motionMagicChanged) {
            motorConfig.MotionMagic.MotionMagicCruiseVelocity = tuneCruiseVelocity.get();
            motorConfig.MotionMagic.MotionMagicAcceleration = tuneAcceleration.get();
            motorConfig.MotionMagic.MotionMagicJerk = tuneJerk.get();
            var status = armMotor.getConfigurator().apply(motorConfig.MotionMagic, 0.050);
            Logger.recordOutput("Arm/Tuning/MotionMagicApplyStatus", status.toString());
        }

        Logger.recordOutput("Arm/MotionMagic/kS", motorConfig.Slot0.kS);
        Logger.recordOutput("Arm/MotionMagic/kV", motorConfig.Slot0.kV);
        Logger.recordOutput("Arm/MotionMagic/kA", motorConfig.Slot0.kA);
        Logger.recordOutput("Arm/MotionMagic/kP", motorConfig.Slot0.kP);
        Logger.recordOutput("Arm/MotionMagic/kI", motorConfig.Slot0.kI);
        Logger.recordOutput("Arm/MotionMagic/kD", motorConfig.Slot0.kD);
        Logger.recordOutput("Arm/MotionMagic/kG", motorConfig.Slot0.kG);
        Logger.recordOutput("Arm/MotionMagic/GravityArmPositionOffset", motorConfig.Slot0.GravityArmPositionOffset);
        Logger.recordOutput("Arm/MotionMagic/CruiseVelocity", motorConfig.MotionMagic.MotionMagicCruiseVelocity);
        Logger.recordOutput("Arm/MotionMagic/Acceleration", motorConfig.MotionMagic.MotionMagicAcceleration);
        Logger.recordOutput("Arm/MotionMagic/Jerk", motorConfig.MotionMagic.MotionMagicJerk);
    }

    @Override
    public void simulationPeriodic() {
        var motorSim = armMotor.getSimState();
        var encoderSim = armCANcoder.getSimState();
        motorSim.setSupplyVoltage(RobotController.getBatteryVoltage());
        encoderSim.setSupplyVoltage(RobotController.getBatteryVoltage());
        motorSim.setMotorType(com.ctre.phoenix6.sim.TalonFXSimState.MotorType.KrakenX60);

        armSim.setInputVoltage(motorSim.getMotorVoltage());
        armSim.update(0.020);

        double angleRadians = armSim.getAngleRads();
        double velocityRadiansPerSecond = armSim.getVelocityRadPerSec();
        double armRotations = angleRadians / (2.0 * Math.PI);
        double armRotationsPerSecond = velocityRadiansPerSecond / (2.0 * Math.PI);

        motorSim.setRawRotorPosition(
                armRotations * ArmConstants.kSimulationMotorRotationsPerArmRotation);
        motorSim.setRotorVelocity(
                armRotationsPerSecond * ArmConstants.kSimulationMotorRotationsPerArmRotation);
        encoderSim.setRawPosition(
                armRotations * ArmConstants.kSimulationCANcoderRotationsPerArmRotation);
        encoderSim.setVelocity(
                armRotationsPerSecond * ArmConstants.kSimulationCANcoderRotationsPerArmRotation);

        if (armFollower != null) {
            var followerSim = armFollower.getSimState();
            followerSim.setSupplyVoltage(RobotController.getBatteryVoltage());
            followerSim.setMotorType(com.ctre.phoenix6.sim.TalonFXSimState.MotorType.KrakenX60);
            followerSim.setRawRotorPosition(
                    armRotations * ArmConstants.kSimulationMotorRotationsPerArmRotation);
            followerSim.setRotorVelocity(
                    armRotationsPerSecond * ArmConstants.kSimulationMotorRotationsPerArmRotation);
        }

        armLigament.setAngle(Rotation2d.fromRadians(angleRadians));
        Logger.recordOutput("Arm/Simulation/AngleDegrees", Math.toDegrees(angleRadians));
        Logger.recordOutput("Arm/Simulation/VelocityDegreesPerSecond", Math.toDegrees(velocityRadiansPerSecond));
        Logger.recordOutput("Arm/Simulation/CurrentAmps", armSim.getCurrentDrawAmps());
    }
}
