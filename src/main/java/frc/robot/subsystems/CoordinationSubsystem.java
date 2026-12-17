// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.ArmConstants;
import frc.robot.Constants.RobotConstants;
import frc.robot.RobotContainer;
import frc.robot.subsystems.ArmSubsystem.ArmArmState;
import frc.robot.subsystems.ArmSubsystem.ArmEndState;
import frc.robot.subsystems.ElevatorSubsystem.ElevatorState;

public class CoordinationSubsystem extends SubsystemBase {
    public final String logName = "Coord";

    public enum RobotState {
        STORE,
        ALGAE_STORE,

        CORAL_WAIT,
        CORAL_INTAKE,
        ALGAE_WAIT,
        ALGAE_INTAKE,

        L1_READY,
        L1_SCORE,
        L2_READY,
        L2_SCORE,
        L3_READY,
        L3_SCORE,
        L4_READY,
        L4_SCORE,
        ALGAE_READY,
        ALGAE_SCORE,

        INIT,
        ZEROING
    }

    private RobotState state = RobotState.INIT;
    
    boolean elevatorZeroed = false;
    boolean elevatorSafe = false;
    boolean elevatorAtSetpoint = false;
    boolean armSafe = false;
    boolean armAtSetpoint = false;

    boolean dontSetSubsystemStates = false;
    boolean safetyArmSetpointSafe = false;
    boolean safetyArmSetpointUnsafe = false;
    boolean safetyArmSetpointSafeIgnoreZero = false;

    private CoordinationSubsystem() {
    }

    @Override
    public void periodic() {
        applyState();
        publishLogs();
    }
    @SuppressWarnings("unused")
    private void applyState() {
        ElevatorState stateElevator = ElevatorState.HOLD;
        ArmArmState stateArmArm = ArmArmState.HOLD;
        ArmEndState stateArmEnd = ArmEndState.HOLD;

        elevatorZeroed = RobotContainer.subElevator.isZeroed();
        elevatorSafe = RobotContainer.subElevator.isSafe();
        elevatorAtSetpoint = RobotContainer.subElevator.isAtSetpoint();
        armSafe = RobotContainer.subArm.isSafeArm();
        armAtSetpoint = RobotContainer.subArm.isAtSetpointArm();

        dontSetSubsystemStates = false;
        safetyArmSetpointSafe = false;
        safetyArmSetpointUnsafe = false;
        safetyArmSetpointSafeIgnoreZero = false;

        switch (state) {
            case STORE:
                stateElevator = ElevatorState.STORE;
                stateArmArm = ArmArmState.STORE;
                stateArmEnd = ArmEndState.HOLD;
                safetyArmSetpointSafe = true;
                break;
            case ALGAE_STORE:
                stateElevator = ElevatorState.ALGAE_STORE;
                stateArmArm = ArmArmState.STORE;
                stateArmEnd = ArmEndState.HOLD;
                safetyArmSetpointSafe = true;
                break;

            case CORAL_WAIT:
                stateElevator = ElevatorState.CORAL_WAIT;
                stateArmArm = ArmArmState.CORAL_WAIT;
                stateArmEnd = ArmEndState.HOLD;
                safetyArmSetpointUnsafe = true;
                break;
            case CORAL_INTAKE:
                stateElevator = ElevatorState.CORAL_INTAKE;
                stateArmArm = ArmArmState.CORAL_INTAKE;
                stateArmEnd = ArmEndState.INTAKE;
                safetyArmSetpointUnsafe = true;
                break;
            case ALGAE_WAIT:
                stateElevator = ElevatorState.ALGAE_WAIT;
                stateArmArm = ArmArmState.ALGAE_WAIT;
                stateArmEnd = ArmEndState.HOLD;
                safetyArmSetpointSafe = true; // TODO: Safety type
                break;
            case ALGAE_INTAKE:
                stateElevator = ElevatorState.ALGAE_INTAKE;
                stateArmArm = ArmArmState.ALGAE_INTAKE;
                stateArmEnd = ArmEndState.INTAKE;
                safetyArmSetpointSafe = true; // TODO: Safety type
                break;
                
            case L1_READY:
                stateElevator = ElevatorState.L1;
                stateArmArm = ArmArmState.CORAL_READY;
                stateArmEnd = ArmEndState.HOLD;
                safetyArmSetpointSafe = true;
                break;
            case L1_SCORE:
                stateElevator = ElevatorState.L1;
                stateArmArm = ArmArmState.CORAL_SCORE;
                stateArmEnd = isElevatorAndArmAtSetpoint(false) ? ArmEndState.OUTTAKE : ArmEndState.HOLD;
                safetyArmSetpointSafe = true;
                break;
            case L2_READY:
                stateElevator = ElevatorState.L2;
                stateArmArm = ArmArmState.CORAL_READY;
                stateArmEnd = ArmEndState.HOLD;
                safetyArmSetpointSafe = true;
                break;
            case L2_SCORE:
                stateElevator = ElevatorState.L2;
                stateArmArm = ArmArmState.CORAL_SCORE;
                stateArmEnd = isElevatorAndArmAtSetpoint(false) && ArmConstants.Extras.doOuttakeL234 ? ArmEndState.OUTTAKE : ArmEndState.HOLD;
                safetyArmSetpointSafe = true;
                break;
            case L3_READY:
                stateElevator = ElevatorState.L3;
                stateArmArm = ArmArmState.CORAL_READY;
                stateArmEnd = ArmEndState.HOLD;
                safetyArmSetpointSafe = true;
                break;
            case L3_SCORE:
                stateElevator = ElevatorState.L3;
                stateArmArm = ArmArmState.CORAL_SCORE;
                stateArmEnd = isElevatorAndArmAtSetpoint(false) && ArmConstants.Extras.doOuttakeL234 ? ArmEndState.OUTTAKE : ArmEndState.HOLD;
                safetyArmSetpointSafe = true;
                break;
            case L4_READY:
                stateElevator = ElevatorState.L4;
                stateArmArm = ArmArmState.CORAL_READY;
                stateArmEnd = ArmEndState.HOLD;
                safetyArmSetpointSafe = true;
                break;
            case L4_SCORE:
                stateElevator = ElevatorState.L4;
                stateArmArm = ArmArmState.CORAL_SCORE;
                stateArmEnd = isElevatorAndArmAtSetpoint(false) && ArmConstants.Extras.doOuttakeL234 ? ArmEndState.OUTTAKE : ArmEndState.HOLD;
                safetyArmSetpointSafe = true;
                break;
            case ALGAE_READY:
                stateElevator = ElevatorState.ALGAE;
                stateArmArm = ArmArmState.ALGAE_READY;
                stateArmEnd = ArmEndState.HOLD;
                safetyArmSetpointSafe = true;
                break;
            case ALGAE_SCORE:
                stateElevator = ElevatorState.ALGAE;
                stateArmArm = ArmArmState.ALGAE_SCORE;
                stateArmEnd = isElevatorAndArmAtSetpoint(false) ? ArmEndState.OUTTAKE : ArmEndState.HOLD;
                safetyArmSetpointSafe = true;
                break;
            
            case INIT:
                stateElevator = ElevatorState.ZEROING;
                stateArmArm = ArmArmState.STORE;
                stateArmEnd = ArmEndState.HOLD;
                safetyArmSetpointSafeIgnoreZero = true;
                if (armSafe) state = RobotState.ZEROING;
                break;
            case ZEROING:
                // Elevator state is automatically set to STORE after zeroing
                dontSetSubsystemStates = true;
                if (elevatorZeroed) state = RobotState.STORE;
                break;
        }

        if (safetyArmSetpointSafe || safetyArmSetpointSafeIgnoreZero) {
            if (!armSafe) stateElevator = elevatorSafe ? ElevatorState.HOLD : (safetyArmSetpointSafeIgnoreZero ? ElevatorState.INIT : ElevatorState.SAFE);
            if (!elevatorSafe && !armSafe) stateArmArm = ArmArmState.HOLD;
        } else if (safetyArmSetpointUnsafe) {
            if (armSafe || !armAtSetpoint) stateElevator = elevatorSafe ? ElevatorState.HOLD : ElevatorState.SAFE;
            if (!elevatorSafe && armSafe) stateArmArm = ArmArmState.HOLD;
        }

        if (!dontSetSubsystemStates) {
            RobotContainer.subElevator.setState(stateElevator);
            RobotContainer.subArm.setStateArm(stateArmArm);
            RobotContainer.subArm.setStateEnd(stateArmEnd);
        }
    }
    private void publishLogs() {
        Logger.recordOutput(RobotConstants.LOG_ROOT + "/" + logName + "/State", state);
        
        Logger.recordOutput(RobotConstants.LOG_ROOT + "/" + logName + "/Subsystems/Elevator/Zeroed", elevatorZeroed);
        Logger.recordOutput(RobotConstants.LOG_ROOT + "/" + logName + "/Subsystems/Elevator/Safe", elevatorSafe);
        Logger.recordOutput(RobotConstants.LOG_ROOT + "/" + logName + "/Subsystems/Elevator/At Setpoint", elevatorAtSetpoint);
        Logger.recordOutput(RobotConstants.LOG_ROOT + "/" + logName + "/Subsystems/Arm/Safe", armSafe);
        Logger.recordOutput(RobotConstants.LOG_ROOT + "/" + logName + "/Subsystems/Arm/At Setpoint", armAtSetpoint);
        
        Logger.recordOutput(RobotConstants.LOG_ROOT + "/" + logName + "/States/Don't Set Subsystems", dontSetSubsystemStates);
        Logger.recordOutput(RobotConstants.LOG_ROOT + "/" + logName + "/States/Safety (Safe Setpoint)", safetyArmSetpointSafe);
        Logger.recordOutput(RobotConstants.LOG_ROOT + "/" + logName + "/States/Safety (Unsafe Setpoint)", safetyArmSetpointUnsafe);
        Logger.recordOutput(RobotConstants.LOG_ROOT + "/" + logName + "/States/Safety (Safe Setpoint, Ignore Zero)", safetyArmSetpointSafeIgnoreZero);
    }

    /** allowHoldStates should default to false */
    public boolean isElevatorAndArmAtSetpoint(boolean allowHoldStates) {
        return (
            RobotContainer.subElevator.isAtSetpoint() &&
            RobotContainer.subArm.isAtSetpointArm()
        ) &&
        (allowHoldStates || (
            RobotContainer.subElevator.getState() != ElevatorState.HOLD &&
            RobotContainer.subArm.getStateArm() != ArmArmState.HOLD
        ));
    }

    public RobotState getState() {
        return state;
    }
    public void setState(RobotState newState) {
        if (state == RobotState.INIT || state == RobotState.ZEROING) return;
        if (newState == RobotState.ZEROING) newState = RobotState.INIT;
        state = newState;
    }
    public Command setStateCmd(RobotState newState) {
        return new InstantCommand(() -> setState(newState));
    }

    private static CoordinationSubsystem INSTANCE;
    public static CoordinationSubsystem getInstance() {
        if (INSTANCE == null) INSTANCE = new CoordinationSubsystem();
        return INSTANCE;
    }
}
