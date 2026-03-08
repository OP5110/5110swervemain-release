package frc.robot.commands;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.subsystems.ClimberSubsystem;

public class ClimbToTopLatchCommand extends Command {

    private enum Stage {
        WAIT_FOR_UNLATCH,
        MOVE_CLIMBER_TO_TOP,
        LOCK_AT_TOP,
        WAIT_FOR_RELOCK,
        DONE
    }

    private final ClimberSubsystem climber;
    private final Timer stageTimer = new Timer();
    private Stage stage = Stage.WAIT_FOR_UNLATCH;

    public ClimbToTopLatchCommand(ClimberSubsystem climber) {
        this.climber = climber;
        addRequirements(climber);
    }

    @Override
    public void initialize() {
        stage = Stage.WAIT_FOR_UNLATCH;
        stageTimer.restart();
        climber.disableTopLockDownOnly();
        climber.stopMotor();
        climber.disengageLatch();
    }

    @Override
    public void execute() {
        switch (stage) {
            case WAIT_FOR_UNLATCH:
                climber.stopMotor();
                climber.disengageLatch();
                if (stageTimer.hasElapsed(climber.getLatchReleaseDelaySec())) {
                    stage = Stage.MOVE_CLIMBER_TO_TOP;
                }
                break;

            case MOVE_CLIMBER_TO_TOP:
                climber.disengageLatch();
                if (climber.isAtMaxPosition()) {
                    climber.stopMotor();
                    stage = Stage.LOCK_AT_TOP;
                } else {
                    climber.run(Constants.Climber.MOVE_TO_TOP_PERCENT);
                }
                break;

            case LOCK_AT_TOP:
                climber.stopMotor();
                climber.setLatchPosition(Constants.Climber.TOP_LOCK_POSITION);
                if (climber.isLatchAtPosition(Constants.Climber.TOP_LOCK_POSITION)) {
                    stageTimer.restart();
                    stage = Stage.WAIT_FOR_RELOCK;
                }
                break;

            case WAIT_FOR_RELOCK:
                climber.stopMotor();
                climber.setLatchPosition(Constants.Climber.TOP_LOCK_POSITION);
                if (stageTimer.hasElapsed(climber.getLatchReleaseDelaySec())) {
                    climber.enableTopLockDownOnly();
                    stage = Stage.DONE;
                }
                break;

            case DONE:
                climber.stopMotor();
                break;
        }
    }

    @Override
    public void end(boolean interrupted) {
        climber.stopMotor();
        if (interrupted) {
            climber.disableTopLockDownOnly();
        }
    }

    @Override
    public boolean isFinished() {
        return stage == Stage.DONE;
    }
}
