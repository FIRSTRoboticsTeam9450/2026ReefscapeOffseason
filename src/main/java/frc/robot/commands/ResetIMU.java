package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.CommandSwerveDrivetrain;

public class ResetIMU extends Command {
    private CommandSwerveDrivetrain subDrivetrain;

    public ResetIMU(CommandSwerveDrivetrain drivetrain) {
        addRequirements(drivetrain);
        subDrivetrain = drivetrain;
    }

    @Override
    public void initialize() {
        subDrivetrain.seedFieldCentric();
    }
    @Override
    public void execute() {
    }

    @Override
    public void end(boolean interrupted) {
    }
    @Override
    public boolean isFinished() {
        return true;
    }
}
