package frc.robot.commands;

import java.util.function.DoubleSupplier;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.ClimberSubsystem;

public class RunClimberFromTriggersCommand extends Command {

    private final ClimberSubsystem climber;
    private final DoubleSupplier upSupplier;
    private final DoubleSupplier downSupplier;
    private final double maxOutput;
    private final double deadband;

    public RunClimberFromTriggersCommand(
        ClimberSubsystem climber,
        DoubleSupplier upSupplier,
        DoubleSupplier downSupplier,
        double maxOutput,
        double deadband
    ) {
        this.climber = climber;
        this.upSupplier = upSupplier;
        this.downSupplier = downSupplier;
        this.maxOutput = maxOutput;
        this.deadband = deadband;
        addRequirements(climber);
    }

    @Override
    public void execute() {
        double up = MathUtil.clamp(upSupplier.getAsDouble(), 0.0, 1.0);
        double down = MathUtil.clamp(downSupplier.getAsDouble(), 0.0, 1.0);
        double percent = (up - down) * maxOutput;

        if (Math.abs(percent) < deadband) {
            percent = 0.0;
        }

        climber.run(percent);
    }

    @Override
    public void end(boolean interrupted) {
        climber.stopAndHold();
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}
