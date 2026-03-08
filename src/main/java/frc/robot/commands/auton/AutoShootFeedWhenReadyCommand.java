package frc.robot.commands.auton;

import java.util.function.DoubleSupplier;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.subsystems.ConveyorSubsystem;
import frc.robot.subsystems.ShooterFlywheelSubsystem;

public class AutoShootFeedWhenReadyCommand extends Command {

    private final ShooterFlywheelSubsystem shooter;
    private final ConveyorSubsystem conveyor;
    private final DoubleSupplier rpmSupplier;
    private final double durationSec;
    private final Timer timer = new Timer();

    public AutoShootFeedWhenReadyCommand(
        ShooterFlywheelSubsystem shooter,
        ConveyorSubsystem conveyor,
        DoubleSupplier rpmSupplier,
        double durationSec
    ) {
        this.shooter = shooter;
        this.conveyor = conveyor;
        this.rpmSupplier = rpmSupplier;
        this.durationSec = Math.max(0.0, durationSec);

        addRequirements(shooter, conveyor);
    }

    @Override
    public void initialize() {
        timer.restart();
        conveyor.stop();
        SmartDashboard.putString("Shooter/FeedState", "AutoFeedSpinningUp");
        SmartDashboard.putString("AutoShoot/State", "AutoFeedSpinningUp");
        SmartDashboard.putNumber("AutoShoot/DurationSec", durationSec);
    }

    @Override
    public void execute() {
        shooter.setTargetRPM(rpmSupplier.getAsDouble());

        double feedPower = MathUtil.clamp(Constants.ShooterTune.CONVEYOR_FEED_POWER_DEFAULT, -1.0, 1.0);
        double holdPower = MathUtil.clamp(Constants.ShooterTune.CONVEYOR_HOLD_POWER_DEFAULT, -1.0, 1.0);
        double toleranceRpm = Math.abs(Constants.ShooterTune.AT_SPEED_TOL_RPM_DEFAULT);
        double targetRpm = Math.abs(shooter.getTargetRPM());
        double currentRpm = Math.abs(shooter.getCurrentRPM());
        boolean atTargetNow = targetRpm > 1e-3 && currentRpm >= (targetRpm - toleranceRpm);
        boolean canFeed = shooter.atSpeed() || atTargetNow;

        String feedState;
        if (canFeed) {
            conveyor.run(feedPower);
            feedState = "AutoFeedFeeding";
        } else {
            conveyor.run(holdPower);
            feedState = shooter.isUsingBoost() ? "AutoFeedRecovering" : "AutoFeedSpinningUp";
        }

        // Realtime dashboard publishing disabled to reduce loop overflows.
        // SmartDashboard.putBoolean("AutoShoot/FeedReady", canFeed);
        // SmartDashboard.putNumber("AutoShoot/TargetRPM", targetRpm);
        // SmartDashboard.putNumber("AutoShoot/CurrentRPM", currentRpm);
        // SmartDashboard.putString("Shooter/FeedState", feedState);
        // SmartDashboard.putString("AutoShoot/State", feedState);
        // SmartDashboard.putNumber("AutoShoot/ElapsedSec", timer.get());
        // SmartDashboard.putNumber("AutoShoot/RemainingSec", Math.max(0.0, durationSec - timer.get()));
    }

    @Override
    public void end(boolean interrupted) {
        timer.stop();
        conveyor.stop();
        shooter.stop();
        SmartDashboard.putString("Shooter/FeedState", "Idle");
        SmartDashboard.putString("AutoShoot/State", interrupted ? "AutoFeedInterrupted" : "AutoFeedComplete");
    }

    @Override
    public boolean isFinished() {
        return timer.hasElapsed(durationSec);
    }
}
