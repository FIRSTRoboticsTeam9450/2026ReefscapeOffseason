package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.robot.subsystems.swerve.CommandSwerveDrivetrain;

public class ResetIMU extends InstantCommand {
    public ResetIMU(CommandSwerveDrivetrain drivetrain) {
        super(drivetrain::seedFieldCentric, drivetrain);
    }
}
