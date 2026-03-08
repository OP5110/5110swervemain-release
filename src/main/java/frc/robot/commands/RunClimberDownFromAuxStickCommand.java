package frc.robot.commands;

import java.util.function.DoubleSupplier;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.ClimberSubsystem;

public class RunClimberDownFromAuxStickCommand extends Command {

    private final ClimberSubsystem climber;
    private final DoubleSupplier rightYSupplier;
    private final double deadband;
    private final double maxOutput;

    public RunClimberDownFromAuxStickCommand(
        ClimberSubsystem climber,
        DoubleSupplier rightYSupplier,
        double deadband,
        double maxOutput
    ) {
        this.climber = climber;
        this.rightYSupplier = rightYSupplier;
        this.deadband = deadband;
        this.maxOutput = maxOutput;
        addRequirements(climber);
    }

    @Override
    public void execute() {
        if (!climber.isTopLockDownOnlyEnabled()) {
            climber.stopMotor();
            return;
        }

        double downRequest = MathUtil.clamp(rightYSupplier.getAsDouble(), 0.0, 1.0);
        double percent = -downRequest * maxOutput;

        if (Math.abs(percent) < deadband) {
            climber.stopMotor();
            return;
        }

        climber.run(percent);
    }

    @Override
    public void end(boolean interrupted) {
        climber.stopMotor();
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}
