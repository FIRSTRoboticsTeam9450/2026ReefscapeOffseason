package frc.robot.subsystems.coordination;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

/** Stores the selected Reefscape coral level and side. */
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

    public Coordination() {}

    /** Selects a coral height only. It does not move or score the mechanisms. */
    public void selectCoralLevel(CoralLevel level) {
        selectedCoralLevel = level;
    }

    /** Side selection is kept separate from the coral level. */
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
