// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class CoordinationSubsystem extends SubsystemBase { // TODO
    private CoordinationSubsystem() {
    }

    @Override
    public void periodic() {
    }

    private static CoordinationSubsystem INSTANCE;
    public static CoordinationSubsystem getInstance() {
        if (INSTANCE == null) INSTANCE = new CoordinationSubsystem();
        return INSTANCE;
    }
}
