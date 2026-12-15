// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.RobotConstants;
import frc.robot.RobotContainer;
import frc.robot.subsystems.ArmSubsystem.ArmArmState;
import frc.robot.subsystems.ArmSubsystem.ArmEndState;
import frc.robot.subsystems.ElevatorSubsystem.ElevatorState;

public class CoordinationSubsystem extends SubsystemBase { // TODO: Coord sub
    public final String logName = "Coord";

    public enum RobotState {
        STORE,
        CORAL_INTAKE,
        ALGAE_INTAKE,
        HOLD,
        L1,
        L2,
        L3,
        L4,
        ALGAE
    }

    private RobotState state = RobotState.STORE;

    private CoordinationSubsystem() {
    }

    @Override
    public void periodic() {
        // applyState();
        publishLogs();
    }
    private void applyState() {
        ElevatorState stateElevator = ElevatorState.STORE;
        ArmArmState stateArmArm = ArmArmState.STORE;
        ArmEndState stateArmEnd = ArmEndState.HOLD;

        switch (state) {
            case STORE:
                stateElevator = ElevatorState.STORE;
                stateArmArm = ArmArmState.STORE;
                stateArmEnd = ArmEndState.HOLD;
                break;
            case CORAL_INTAKE:
                stateElevator = ElevatorState.STORE;
                stateArmArm = ArmArmState.STORE;
                stateArmEnd = ArmEndState.HOLD;
                break;
            case ALGAE_INTAKE:
                stateElevator = ElevatorState.STORE;
                stateArmArm = ArmArmState.STORE;
                stateArmEnd = ArmEndState.HOLD;
                break;
            case HOLD:
                stateElevator = ElevatorState.STORE;
                stateArmArm = ArmArmState.STORE;
                stateArmEnd = ArmEndState.HOLD;
                break;
            case L1:
                stateElevator = ElevatorState.STORE;
                stateArmArm = ArmArmState.STORE;
                stateArmEnd = ArmEndState.HOLD;
                break;
            case L2:
                stateElevator = ElevatorState.STORE;
                stateArmArm = ArmArmState.STORE;
                stateArmEnd = ArmEndState.HOLD;
                break;
            case L3:
                stateElevator = ElevatorState.STORE;
                stateArmArm = ArmArmState.STORE;
                stateArmEnd = ArmEndState.HOLD;
                break;
            case L4:
                stateElevator = ElevatorState.STORE;
                stateArmArm = ArmArmState.STORE;
                stateArmEnd = ArmEndState.HOLD;
                break;
            case ALGAE:
                stateElevator = ElevatorState.STORE;
                stateArmArm = ArmArmState.STORE;
                stateArmEnd = ArmEndState.HOLD;
                break;
        }

        RobotContainer.subElevator.setState(stateElevator);
        RobotContainer.subArm.setStateArm(stateArmArm);
        RobotContainer.subArm.setStateEnd(stateArmEnd);
    }
    private void publishLogs() {
        Logger.recordOutput(RobotConstants.LOG_ROOT + "/" + logName + "/State", state);
    }

    public void setState(RobotState newState) {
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
