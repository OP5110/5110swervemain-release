package frc.robot.commands;

import java.util.function.DoubleSupplier;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.ShooterFlywheelSubsystem;

public class SpinShooterAtRpmCommand extends Command {

    private final ShooterFlywheelSubsystem shooter;
    private final DoubleSupplier rpmSupplier;

    public SpinShooterAtRpmCommand(
        ShooterFlywheelSubsystem shooter,
        DoubleSupplier rpmSupplier
    ) {
        this.shooter = shooter;
        this.rpmSupplier = rpmSupplier;

        addRequirements(shooter);
    }

    @Override
    public void initialize() {
        SmartDashboard.putString("Shooter/FeedState", "SpinOnlySpinningUp");
        SmartDashboard.putString("AutoShoot/State", "SpinOnlySpinningUp");
    }

    @Override
    public void execute() {
        double targetRpm = rpmSupplier.getAsDouble();
        shooter.setTargetRPM(targetRpm);

        String state;
        if (shooter.isUsingBoost()) {
            state = "SpinOnlyBoosting";
        } else if (shooter.atSpeed()) {
            state = "SpinOnlyAtSpeed";
        } else {
            state = "SpinOnlySpinningUp";
        }

        // Realtime dashboard publishing disabled to reduce loop overflows.
        // SmartDashboard.putNumber("AutoShoot/SpinOnlyTargetRPM", targetRpm);
        // SmartDashboard.putString("Shooter/FeedState", state);
        // SmartDashboard.putString("AutoShoot/State", state);
    }

    @Override
    public void end(boolean interrupted) {
        shooter.stop();
        SmartDashboard.putString("Shooter/FeedState", "Idle");
        SmartDashboard.putString("AutoShoot/State", interrupted ? "SpinOnlyInterrupted" : "SpinOnlyComplete");
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}
