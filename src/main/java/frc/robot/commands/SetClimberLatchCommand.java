package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.ClimberSubsystem;

public class SetClimberLatchCommand extends Command {

    private final ClimberSubsystem climber;
    private final boolean engage;

    public SetClimberLatchCommand(ClimberSubsystem climber, boolean engage) {
        this.climber = climber;
        this.engage = engage;
        addRequirements(climber);
    }

    @Override
    public void initialize() {
        if (engage) {
            climber.engageLatch();
        } else {
            climber.disengageLatch();
        }
    }

    @Override
    public boolean isFinished() {
        return true;
    }
}
