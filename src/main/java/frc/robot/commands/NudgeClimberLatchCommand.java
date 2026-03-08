package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.ClimberSubsystem;

public class NudgeClimberLatchCommand extends Command {

    private final ClimberSubsystem climber;
    private final boolean nudgeUp;

    public NudgeClimberLatchCommand(ClimberSubsystem climber, boolean nudgeUp) {
        this.climber = climber;
        this.nudgeUp = nudgeUp;
        addRequirements(climber);
    }

    @Override
    public void initialize() {
        if (nudgeUp) {
            climber.nudgeLatchUp();
        } else {
            climber.nudgeLatchDown();
        }
    }

    @Override
    public boolean isFinished() {
        return true;
    }
}
