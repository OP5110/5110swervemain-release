package frc.robot.commands;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.subsystems.ConveyorSubsystem;
import frc.robot.subsystems.ShooterFlywheelSubsystem;

public class FeedConveyorWhenShooterReadyCommand extends Command {

    private final ConveyorSubsystem conveyor;
    private final ShooterFlywheelSubsystem shooter;

    public FeedConveyorWhenShooterReadyCommand(
        ConveyorSubsystem conveyor,
        ShooterFlywheelSubsystem shooter
    ) {
        this.conveyor = conveyor;
        this.shooter = shooter;

        addRequirements(conveyor);
    }

    @Override
    public void execute() {
        double feedPower = MathUtil.clamp(Constants.ShooterTune.CONVEYOR_FEED_POWER_DEFAULT, -1.0, 1.0);
        double toleranceRpm = Math.abs(Constants.ShooterTune.AT_SPEED_TOL_RPM_DEFAULT);
        double targetRpm = Math.abs(shooter.getTargetRPM());
        double currentRpm = Math.abs(shooter.getCurrentRPM());

        // Manual feed should be allowed once the wheel is effectively at target,
        // even if the boost flag is still active or the stable-time latch has not
        // flipped yet.
        boolean atTargetNow = targetRpm > 1e-3 && currentRpm >= (targetRpm - toleranceRpm);
        boolean canFeed = shooter.atSpeed() || atTargetNow;

        // Realtime dashboard publishing disabled to reduce loop overflows.
        // SmartDashboard.putBoolean("Shooter/ManualFeedReady", canFeed);
        // SmartDashboard.putNumber("Shooter/ManualFeedTargetRPM", targetRpm);
        // SmartDashboard.putNumber("Shooter/ManualFeedCurrentRPM", currentRpm);

        if (canFeed) {
            conveyor.run(feedPower);
        } else {
            conveyor.stop();
        }
    }

    @Override
    public void end(boolean interrupted) {
        conveyor.stop();
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}
