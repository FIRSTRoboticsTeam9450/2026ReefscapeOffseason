package frc.robot.subsystems.coordination;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Coordination extends SubsystemBase {
    public enum CoralLevel {
        L1,
        L2,
        L3,
        L4
    }

    public enum ScoringSide {
        UNSELECTED,
        INTAKE_SIDE,
        NON_INTAKE_SIDE
    }

    private CoralLevel selectedCoralLevel = CoralLevel.L1;
    private ScoringSide selectedScoringSide = ScoringSide.UNSELECTED;

    public void selectCoralLevel(CoralLevel level) {
        selectedCoralLevel = level;
    }

    public void selectScoringSide(ScoringSide side) {
        selectedScoringSide = side;
    }

    public CoralLevel getSelectedCoralLevel() {
        return selectedCoralLevel;
    }

    public ScoringSide getSelectedScoringSide() {
        return selectedScoringSide;
    }

    @Override
    public void periodic() {
        Logger.recordOutput("Coordination/SelectedCoralLevel", selectedCoralLevel.name());
        Logger.recordOutput("Coordination/SelectedScoringSide", selectedScoringSide.name());
    }
}
