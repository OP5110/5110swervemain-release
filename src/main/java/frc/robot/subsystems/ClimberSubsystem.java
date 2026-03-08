package frc.robot.subsystems;

import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.Servo;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

public class ClimberSubsystem extends SubsystemBase {

    private static final double LATCH_MANUAL_STEP = 0.02;
    private static final double DEGREES_PER_ROTATION = 360.0;

    private final TalonFX climberMotor;
    private final Servo climberLatchServo;

    private final DutyCycleOut dutyRequest = new DutyCycleOut(0).withEnableFOC(true);
    private boolean latchCommandedEngaged = false;
    private boolean waitingForLatchRelease = false;
    private double latchReleaseReadyTimestampSec = 0.0;
    private double pendingRunPercent = 0.0;
    private boolean topLockDownOnlyEnabled = false;

    public ClimberSubsystem() {
        climberMotor = new TalonFX(Constants.CanIds.CLIMBER_MOTOR, Constants.CanBus.RIO);
        climberLatchServo = new Servo(Constants.PwmPorts.CLIMBER_LATCH_SERVO);

        TalonFXConfiguration config = new TalonFXConfiguration();
        config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        config.CurrentLimits.SupplyCurrentLimit = 40;
        config.CurrentLimits.SupplyCurrentLimitEnable = true;
        config.CurrentLimits.StatorCurrentLimit = 60;
        config.CurrentLimits.StatorCurrentLimitEnable = true;
        climberMotor.getConfigurator().apply(config);

        publishDashboardDefaults();
        // Old auto-latch-on-startup behavior kept for reference:
        // engageLatch();
    }

    public void run(double percent) {
        double clampedPercent = MathUtil.clamp(percent, -1.0, 1.0);

        if (topLockDownOnlyEnabled && clampedPercent > 0.0) {
            stopMotor();
            pendingRunPercent = 0.0;
            return;
        }

        if (wouldExceedHardLimits(clampedPercent)) {
            stopMotor();
            waitingForLatchRelease = false;
            pendingRunPercent = 0.0;
            return;
        }

        if (Math.abs(clampedPercent) < 0.01) {
            stopAndHold();
            return;
        }

        pendingRunPercent = clampedPercent;

        // Old automatic latch-release behavior kept for reference:
        // if (latchCommandedEngaged) {
        //     disengageLatch();
        //     waitingForLatchRelease = true;
        //     latchReleaseReadyTimestampSec = Timer.getFPGATimestamp() + getLatchReleaseDelaySec();
        //     stopMotor();
        //     return;
        // }
        //
        // if (waitingForLatchRelease) {
        //     if (Timer.getFPGATimestamp() < latchReleaseReadyTimestampSec) {
        //         stopMotor();
        //         return;
        //     }
        //     waitingForLatchRelease = false;
        // }
        waitingForLatchRelease = false;
        latchReleaseReadyTimestampSec = 0.0;

        climberMotor.setControl(dutyRequest.withOutput(pendingRunPercent));
    }

    public void stopMotor() {
        climberMotor.setControl(dutyRequest.withOutput(0.0));
    }

    // Backwards-compatible alias used by older call sites.
    public void stopAndHold() {
        stopMotor();
        waitingForLatchRelease = false;
        latchReleaseReadyTimestampSec = 0.0;
        pendingRunPercent = 0.0;
        // Old auto-latch-on-stop behavior kept for reference:
        // engageLatch();
    }

    public void engageLatch() {
        disableTopLockDownOnly();
        latchCommandedEngaged = true;
        setLatchPosition(getLatchEngagedPosition());
    }

    public void disengageLatch() {
        disableTopLockDownOnly();
        latchCommandedEngaged = false;
        setLatchPosition(getLatchDisengagedPosition());
    }

    public void nudgeLatchUp() {
        disableTopLockDownOnly();
        setLatchPosition(climberLatchServo.get() + LATCH_MANUAL_STEP);
        latchCommandedEngaged = isLatchAtEngagedPosition();
    }

    public void nudgeLatchDown() {
        disableTopLockDownOnly();
        setLatchPosition(climberLatchServo.get() - LATCH_MANUAL_STEP);
        latchCommandedEngaged = isLatchAtEngagedPosition();
    }

    public void setLatchPosition(double position) {
        climberLatchServo.set(MathUtil.clamp(position, 0.0, 1.0));
    }

    public boolean isLatchEngaged() {
        return isLatchAtEngagedPosition();
    }

    public boolean isLatchAtPosition(double position) {
        double clampedPosition = MathUtil.clamp(position, 0.0, 1.0);
        return Math.abs(climberLatchServo.get() - clampedPosition) <= Constants.Climber.LATCH_POSITION_TOLERANCE;
    }

    public boolean isAtMaxPosition() {
        return getPositionDegrees() >= Constants.Climber.MAX_POSITION_DEG;
    }

    public boolean isAtMinPosition() {
        return getPositionDegrees() <= Constants.Climber.MIN_POSITION_DEG;
    }

    public void enableTopLockDownOnly() {
        topLockDownOnlyEnabled = true;
    }

    public void disableTopLockDownOnly() {
        topLockDownOnlyEnabled = false;
    }

    public boolean isTopLockDownOnlyEnabled() {
        return topLockDownOnlyEnabled;
    }

    public double getPosition() {
        return climberMotor.getPosition().getValueAsDouble();
    }

    public double getPositionDegrees() {
        return getPosition() * DEGREES_PER_ROTATION;
    }

    public double getSpeedRPM() {
        // Phoenix 6 integrated sensor velocity is rotations/second.
        return climberMotor.getVelocity().getValueAsDouble() * 60.0;
    }

    @Override
    public void periodic() {
        // Realtime dashboard publishing disabled to reduce loop overflows.
        // SmartDashboard.putNumber("Aux/Climber/PositionRot", getPosition());
        // SmartDashboard.putNumber("Aux/Climber/PositionDeg", getPositionDegrees());
        // SmartDashboard.putNumber("Aux/Climber/SpeedRPM", getSpeedRPM());
        // SmartDashboard.putNumber("Aux/Climber/LatchServoPos", climberLatchServo.get());
        // SmartDashboard.putBoolean("Aux/Climber/LatchEngaged", isLatchEngaged());
        // SmartDashboard.putBoolean("Aux/Climber/LatchWaitingRelease", waitingForLatchRelease);
        // SmartDashboard.putNumber("Aux/Climber/LatchReleaseDelaySec", getLatchReleaseDelaySec());
        // SmartDashboard.putBoolean("Aux/Climber/AtMinLimit", isAtMinPosition());
        // SmartDashboard.putBoolean("Aux/Climber/AtMaxLimit", isAtMaxPosition());
        // SmartDashboard.putBoolean("Aux/Climber/TopLockDownOnly", topLockDownOnlyEnabled);
    }

    private void publishDashboardDefaults() {
        SmartDashboard.setDefaultNumber(
            Constants.Climber.LATCH_ENGAGED_POSITION_KEY,
            Constants.Climber.LATCH_ENGAGED_POSITION
        );
        SmartDashboard.setDefaultNumber(
            Constants.Climber.LATCH_DISENGAGED_POSITION_KEY,
            Constants.Climber.LATCH_DISENGAGED_POSITION
        );
        SmartDashboard.setDefaultNumber(
            Constants.Climber.LATCH_RELEASE_DELAY_SEC_KEY,
            Constants.Climber.LATCH_RELEASE_DELAY_SEC
        );
    }

    private double getLatchEngagedPosition() {
        return MathUtil.clamp(
            SmartDashboard.getNumber(
                Constants.Climber.LATCH_ENGAGED_POSITION_KEY,
                Constants.Climber.LATCH_ENGAGED_POSITION
            ),
            0.0,
            1.0
        );
    }

    private double getLatchDisengagedPosition() {
        return MathUtil.clamp(
            SmartDashboard.getNumber(
                Constants.Climber.LATCH_DISENGAGED_POSITION_KEY,
                Constants.Climber.LATCH_DISENGAGED_POSITION
            ),
            0.0,
            1.0
        );
    }

    public double getLatchReleaseDelaySec() {
        return Math.max(
            0.0,
            SmartDashboard.getNumber(
                Constants.Climber.LATCH_RELEASE_DELAY_SEC_KEY,
                Constants.Climber.LATCH_RELEASE_DELAY_SEC
            )
        );
    }

    private boolean isLatchAtEngagedPosition() {
        return Math.abs(climberLatchServo.get() - getLatchEngagedPosition()) < 0.02;
    }

    private boolean wouldExceedHardLimits(double requestedPercent) {
        double positionDegrees = getPositionDegrees();
        return (requestedPercent > 0.0 && positionDegrees >= Constants.Climber.MAX_POSITION_DEG)
                || (requestedPercent < 0.0 && positionDegrees <= Constants.Climber.MIN_POSITION_DEG);
    }
}
