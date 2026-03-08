package frc.robot.commands;

import java.util.function.DoubleSupplier;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.subsystems.ConveyorSubsystem;
import frc.robot.subsystems.ShooterFlywheelSubsystem;

public class AutoDistShootFeedCommand extends Command {

    private final ShooterFlywheelSubsystem shooter;
    private final ConveyorSubsystem conveyor;
    private final DoubleSupplier rpmSupplier;

    public AutoDistShootFeedCommand(
        ShooterFlywheelSubsystem shooter,
        ConveyorSubsystem conveyor,
        DoubleSupplier rpmSupplier
    ) {
        this.shooter = shooter;
        this.conveyor = conveyor;
        this.rpmSupplier = rpmSupplier;

        addRequirements(shooter, conveyor);
    }

    @Override
    public void initialize() {
        conveyor.stop();
        SmartDashboard.putString("Shooter/FeedState", "AutoDistSpinningUp");
        SmartDashboard.putString("AutoShoot/State", "AutoDistSpinningUp");
    }

    @Override
    public void execute() {
        shooter.setTargetRPM(rpmSupplier.getAsDouble());

        double feedPower = MathUtil.clamp(Constants.ShooterTune.CONVEYOR_FEED_POWER_DEFAULT, -1.0, 1.0);
        double holdPower = MathUtil.clamp(Constants.ShooterTune.CONVEYOR_HOLD_POWER_DEFAULT, -1.0, 1.0);
        boolean pauseDuringBoost = Constants.ShooterTune.PAUSE_FEED_WHEN_BOOST_DEFAULT;

        boolean atSpeed = shooter.atSpeed();
        boolean usingBoost = shooter.isUsingBoost();
        boolean canFeed = atSpeed && (!pauseDuringBoost || !usingBoost);

        String feedState;
        if (canFeed) {
            conveyor.run(feedPower);
            feedState = "AutoDistFeeding";
        } else {
            conveyor.run(holdPower);
            if (usingBoost) {
                feedState = "AutoDistBoosting";
            } else if (atSpeed) {
                feedState = "AutoDistReadyHolding";
            } else {
                feedState = "AutoDistSpinningUp";
            }
        }

        // Realtime dashboard publishing disabled to reduce loop overflows.
        // SmartDashboard.putString("Shooter/FeedState", feedState);
        // SmartDashboard.putString("AutoShoot/State", feedState);
    }

    @Override
    public void end(boolean interrupted) {
        conveyor.stop();
        shooter.stop();
        SmartDashboard.putString("Shooter/FeedState", "Idle");
        SmartDashboard.putString("AutoShoot/State", interrupted ? "AutoDistInterrupted" : "Idle");
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}
