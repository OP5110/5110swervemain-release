package frc.robot;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.function.DoubleSupplier;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.shuffleboard.BuiltInWidgets;
import edu.wpi.first.wpilibj.shuffleboard.Shuffleboard;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;

import frc.robot.commands.auton.AutoClimberSequenceCommand;
import frc.robot.commands.AutoAlignFieldCentric;
import frc.robot.commands.AlignToClimbPostCommand;
import frc.robot.commands.AlignToFuelHubCommand;
import frc.robot.commands.ClimbToTopLatchCommand;
import frc.robot.commands.DriveToClimbDistanceCommand;
import frc.robot.commands.FeedConveyorWhenShooterReadyCommand;
import frc.robot.commands.ManualIntakeArmCommand;
import frc.robot.commands.NudgeClimberLatchCommand;
import frc.robot.commands.RunClimberFromTriggersCommand;
import frc.robot.commands.RunConveyorPercentCommand;
import frc.robot.commands.RunIntakeRollerAtRpmCommand;
import frc.robot.commands.SetClimberLatchCommand;
import frc.robot.commands.SetIntakeArmPositionCommand;
import frc.robot.commands.auton.AutoShootFeedWhenReadyCommand;
import frc.robot.commands.auton.RunConveyorForwardAutoCommand;
import frc.robot.commands.auton.RunConveyorReverseAutoCommand;
import frc.robot.commands.auton.RunIntakeForwardAutoCommand;
import frc.robot.commands.auton.RunIntakeReverseAutoCommand;
import frc.robot.commands.ShootAndFeedWhenReady;
import frc.robot.commands.AutoDistShootFeedCommand;
import frc.robot.commands.SpinShooterAtRpmCommand;
import frc.robot.commands.auton.ShootThreeThenLowerArmAndFeedCommand;
import frc.robot.commands.auton.TimedShootAndFeedWhenReadyCommand;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.BlinkinLedSubsystem;
import frc.robot.subsystems.ClimberSubsystem;
import frc.robot.subsystems.ClimbVisionSubsystem;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.ConveyorSubsystem;
import frc.robot.subsystems.IntakeArmSubsystem;
import frc.robot.subsystems.IntakeRollerSubsystem;
import frc.robot.subsystems.ShooterFlywheelSubsystem;

public class RobotContainer {

    private static final double HUB_TAG_DISTANCE_LATCH_SEC = 0.10;

    private record HubTagDistanceSample(
        double estimatedDistanceMeters,
        double averageVisibleTagDistanceMeters,
        int visibleHubTagCount,
        boolean exactFromTagPair
    ) {
        private static final HubTagDistanceSample EMPTY =
            new HubTagDistanceSample(Double.NaN, Double.NaN, 0, false);

        private boolean isValid() {
            return Double.isFinite(estimatedDistanceMeters) && estimatedDistanceMeters > 0.0;
        }
    }

    /* ================= CONTROLLER ================= */
    private final CommandXboxController driverController =
            new CommandXboxController(0);
    private final CommandXboxController auxController =
            new CommandXboxController(1);

    /* ================= DRIVETRAIN ================= */
    public final CommandSwerveDrivetrain drivetrain =
            TunerConstants.createDrivetrain();
    private final IntakeArmSubsystem intakeArm =
            new IntakeArmSubsystem();
    private final IntakeRollerSubsystem intakeRoller =
            new IntakeRollerSubsystem();
    private final ShooterFlywheelSubsystem shooterFlywheel =
            new ShooterFlywheelSubsystem();
    private final ConveyorSubsystem conveyor =
            new ConveyorSubsystem();
    private final ClimberSubsystem climber =
            new ClimberSubsystem();
    private final ClimbVisionSubsystem climbVision =
            new ClimbVisionSubsystem();
    private final BlinkinLedSubsystem ledSubsystem =
            new BlinkinLedSubsystem();
    private final Telemetry telemetry =
            new Telemetry(Constants.RobotContainer.MAX_SPEED);

    /* ================= DRIVE REQUEST ================= */
    private final SwerveRequest.FieldCentric driveRequest =
            new SwerveRequest.FieldCentric()
                    .withDriveRequestType(DriveRequestType.OpenLoopVoltage);
    private final SwerveRequest.ApplyRobotSpeeds autoRequest =
            new SwerveRequest.ApplyRobotSpeeds()
                    .withDriveRequestType(DriveRequestType.Velocity);
    private final SendableChooser<Command> autonomousChooser;

    /* ================= HEADING CONTROL ================= */
    private final PIDController headingPID =
            new PIDController(5.0, 0.0, 0.1);

    private boolean orbitMode = false;
    private boolean headingHoldEnabled = true;
    private boolean headingTargetInitialized = false;
    private double headingStickMagnitude = 0.0;
    private double snapTarget = 0.0;
    private double filteredLimelightHubDistanceMeters = Double.NaN;
    private double lastGoodHubTagDistanceMeters = Double.NaN;
    private double lastGoodHubTagDistanceTimestampSec = Double.NEGATIVE_INFINITY;

    public RobotContainer() {

        headingPID.enableContinuousInput(-Math.PI, Math.PI);

        registerPathPlannerNamedCommands();
        autonomousChooser = configurePathPlannerAutonomous();
        configureBindings();
    }

    private void configureBindings() {
        /* ================= INTAKE ARM MANUAL (AUX RIGHT STICK Y) ================= */
        intakeArm.setDefaultCommand(
                new ManualIntakeArmCommand(
                        intakeArm,
                        auxController::getRightY,
                        Constants.RobotContainer.DEADBAND,
                        intakeArm::getManualSpeedScale
                )
        );

        // Temporary climber down-only default on AUX right stick kept for reference:
        // climber.setDefaultCommand(
        //         new RunClimberDownFromAuxStickCommand(
        //                 climber,
        //                 auxController::getRightY,
        //                 Constants.RobotContainer.DEADBAND,
        //                 Constants.RobotContainer.CLIMBER_MAX_OUTPUT
        //         )
        // );

        /* ================= DEFAULT DRIVE ================= */
        drivetrain.setDefaultCommand(
                drivetrain.run(() -> {

                    double vx = applyDeadband(driverController.getLeftY())
                            * Constants.RobotContainer.DRIVER_TRANSLATION_INVERT
                            * Constants.RobotContainer.MAX_SPEED;
                    double vy = applyDeadband(driverController.getLeftX())
                            * Constants.RobotContainer.DRIVER_TRANSLATION_INVERT
                            * Constants.RobotContainer.MAX_SPEED;

                    if (!headingTargetInitialized) {
                        snapTarget = MathUtil.angleModulus(
                                drivetrain.getPose().getRotation().getRadians());
                        headingTargetInitialized = true;
                        headingHoldEnabled = true;
                        headingPID.reset();
                    }

                    double omega;

                    if (orbitMode) {
                        headingStickMagnitude = 0.0;
                        omega = calculateOrbitOmega();
                    }
                    else {
                        double hx = applyDeadband(driverController.getRightX())
                                * Constants.RobotContainer.HEADING_STICK_X_INVERT;
                        double hy = applyDeadband(driverController.getRightY())
                                * Constants.RobotContainer.HEADING_STICK_Y_INVERT;
                        headingStickMagnitude = Math.hypot(hx, hy);

                        if (headingStickMagnitude >= Constants.RobotContainer.HEADING_STICK_ACTIVATE_RADIUS) {
                            snapTarget = MathUtil.angleModulus(Math.atan2(hx, hy));
                            headingHoldEnabled = true;
                        }

                        omega = headingHoldEnabled ? calculateHeadingHoldOmega() : 0.0;
                    }

                    drivetrain.setControl(
                            driveRequest
                                    .withVelocityX(vx)
                                    .withVelocityY(vy)
                                    .withRotationalRate(omega)
                    );

                    double currentHeading = drivetrain.getPose().getRotation().getRadians();
                    double headingError = MathUtil.angleModulus(snapTarget - currentHeading);
                    // Realtime dashboard publishing disabled to reduce loop overflows.
                    // SmartDashboard.putNumber("Drive/HeadingTargetDeg", Math.toDegrees(snapTarget));
                    // SmartDashboard.putNumber("Drive/HeadingCurrentDeg", Math.toDegrees(currentHeading));
                    // SmartDashboard.putNumber("Drive/HeadingErrorDeg", Math.toDegrees(headingError));
                    // SmartDashboard.putNumber("Drive/HeadingStickMag", headingStickMagnitude);
                    // SmartDashboard.putBoolean("Drive/HeadingHoldEnabled", headingHoldEnabled);
                })
        );

        /* ================= FIELD ORIENT RESET (Press A) ================= */
        driverController.a().onTrue(
                Commands.runOnce(() -> {
                    boolean usedVisionHeading = drivetrain.resetHeadingFromVision();
                    if (!usedVisionHeading) {
                        drivetrain.seedFieldCentric();
                    }
                    snapTarget = MathUtil.angleModulus(
                            drivetrain.getPose().getRotation().getRadians());
                    headingHoldEnabled = true;
                    headingTargetInitialized = true;
                    orbitMode = false;
                    headingPID.reset();
                    SmartDashboard.putString(
                            "Drive/FieldResetSource",
                            usedVisionHeading ? "LimelightHeading" : "GyroSeed"
                    );
                }, drivetrain)
        );

        // Old driver orbit binding kept for reference:
        // driverController.b().whileTrue(
        //         Commands.startEnd(
        //                 () -> {
        //                     orbitMode = true;
        //                     headingPID.reset();
        //                 },
        //                 () -> orbitMode = false
        //         )
        // );

        /* ================= SNAP (POV UP/DOWN) ================= */
        driverController.povUp().onTrue(Commands.runOnce(() -> setSnap(0)));
        driverController.povDown().onTrue(Commands.runOnce(() -> setSnap(180)));

        /* ================= CLIMBER LATCH MANUAL (DRIVER POV RIGHT/LEFT) ================= */
        // driverController.povRight().onTrue(
        //         new NudgeClimberLatchCommand(climber, false)
        // );
        // driverController.povLeft().onTrue(
        //         new NudgeClimberLatchCommand(climber, true)
        // );

        /* ================= ALIGN TO FUEL HUB (Hold X) ================= */
        driverController.x().whileTrue(
                new AlignToFuelHubCommand(drivetrain).repeatedly()
        );

        /* ================= CLIMB POST ALIGN (Hold Y) ================= */
        // driverController.y().whileTrue(
        //         new AlignToClimbPostCommand(drivetrain, climbVision, ledSubsystem).repeatedly()
        // );

        /* ================= CLIMBER DRIVE CONTROL (DRIVER RT/LT) ================= */
        // driverController.rightTrigger(Constants.RobotContainer.TRIGGER_DEADBAND)
        //         .or(driverController.leftTrigger(Constants.RobotContainer.TRIGGER_DEADBAND))
        //         .whileTrue(
        //                 new RunClimberFromTriggersCommand(
        //                         climber,
        //                         driverController::getRightTriggerAxis,
        //                         driverController::getLeftTriggerAxis,
        //                         Constants.RobotContainer.CLIMBER_MAX_OUTPUT,
        //                         Constants.RobotContainer.TRIGGER_DEADBAND
        //                 )
        //         );

        /* ================= CLIMBER LATCH (DRIVER BUMPERS) ================= */
        // driverController.leftBumper().onTrue(
        //         new SetClimberLatchCommand(climber, false)
        // );
        // driverController.rightBumper().onTrue(
        //         new SetClimberLatchCommand(climber, true)
        // );

        /* ================= FIXED RPM INTAKE (AUX TRIGGERS) ================= */
        auxController.rightTrigger(Constants.RobotContainer.TRIGGER_DEADBAND).whileTrue(
                new RunIntakeRollerAtRpmCommand(intakeRoller, 5000.0)
        );

        auxController.leftTrigger(Constants.RobotContainer.TRIGGER_DEADBAND).whileTrue(
                new RunIntakeRollerAtRpmCommand(intakeRoller, -3000.0)
        );

        /* ================= MANUAL SHOOT/FEED (AUX BUMPERS) ================= */
        // Old coordinated shoot/feed command kept for reference:
        // auxController.rightBumper().whileTrue(
        //         new ShootAndFeedWhenReady(
        //                 shooterFlywheel,
        //                 conveyor,
        //                 this::getShootCommandRPM
        //         )
        // );

        // Old coordinated shoot+feed binding kept for reference:
        // auxController.rightBumper().whileTrue(
        //         new AutoDistShootFeedCommand(
        //                 shooterFlywheel,
        //                 conveyor,
        //                 this::getDistanceBasedShootRPM
        //         )
        // );

        auxController.rightBumper().whileTrue(
                new SpinShooterAtRpmCommand(
                        shooterFlywheel,
                        this::getDistanceBasedShootRPM
                )
        );

        auxController.leftBumper().whileTrue(
                new FeedConveyorWhenShooterReadyCommand(
                        conveyor,
                        shooterFlywheel
                )
        );


        // Old AUX intake arm preset bindings kept for reference:
        // auxController.y().onTrue(
        //         new SetIntakeArmPositionCommand(
        //                 intakeArm,
        //                 0.0
        //         )
        // );
        //
        // auxController.x().onTrue(
        //         new SetIntakeArmPositionCommand(
        //                 intakeArm,
        //                 -1535.0
        //         )
        // );

        /* ================= INTAKE ARM PRESETS (AUX Y/B/A) ================= */
        auxController.y().onTrue(
                new SetIntakeArmPositionCommand(
                        intakeArm,
                        intakeArm::getTopSetpointDegrees
                )
        );

        auxController.b().onTrue(
                new SetIntakeArmPositionCommand(
                        intakeArm,
                        intakeArm::getMiddleSetpointDegrees
                )
        );

        auxController.a().onTrue(
                new SetIntakeArmPositionCommand(
                        intakeArm,
                        intakeArm::getBottomSetpointDegrees
                )
        );

        /* ================= CLIMBER TO TOP LOCK (AUX X) ================= */
        // auxController.x().onTrue(
        //         new ClimbToTopLatchCommand(climber)
        // );

        /* ================= SPIN SHOOTER ONLY (AUX START) ================= */
        // Old AUX climb-distance bind kept for reference:
        // auxController.start().onTrue(
        //         new DriveToClimbDistanceCommand(
        //                 drivetrain,
        //                 climbVision,
        //                 Constants.Vision.Climb.TARGET_DISTANCE_METERS
        //         )
        // );
        auxController.start().whileTrue(
                new SpinShooterAtRpmCommand(
                        shooterFlywheel,
                        this::getPresetShotRPM
                )
        );

        // Old trigger shooter bindings (commented out so triggers can control intake):
        // auxController.leftTrigger(0.25).whileTrue(
        //         Commands.sequence(
        //                 new AlignToFuelHubCommand(drivetrain)
        //                         .withTimeout(FUEL_HUB_ALIGN_TIMEOUT_SEC),
        //                 new ShootFromDistanceCommand(
        //                         shooterFlywheel,
        //                         conveyor,
        //                         this::getDistanceToFuelHubMeters,
        //                         SHOOT_CONVEYOR_PERCENT
        //                 )
        //         )
        // );
        //
        // auxController.rightTrigger(0.25).whileTrue(
        //         Commands.startEnd(
        //                 () -> shooterFlywheel.setTargetRPM(TEST_SHOOT_RPM),
        //                 shooterFlywheel::stop,
        //                 shooterFlywheel
        //         )
        // );
    }

    /* ================= ORBIT LOGIC ================= */

    private double calculateOrbitOmega() {

        Pose2d cur = drivetrain.getPose();
        boolean isBlue = isBlueAlliance();

        double hubX = isBlue ? 4.5 : 12.0;
        double hubY = 3.0;

        double dx = hubX - cur.getX();
        double dy = hubY - cur.getY();

        double targetAngle = Math.atan2(dy, dx);

        return MathUtil.clamp(
                headingPID.calculate(
                        cur.getRotation().getRadians(),
                        targetAngle
                ),
                -Constants.RobotContainer.MAX_ROT, Constants.RobotContainer.MAX_ROT
        );
    }

    /* ================= SNAP LOGIC ================= */

    private void setSnap(double degrees) {
        // Keep target inside PID continuous-input bounds (-pi..pi)
        snapTarget = MathUtil.angleModulus(Math.toRadians(degrees));
        headingHoldEnabled = true;
        headingTargetInitialized = true;
        orbitMode = false;
        headingPID.reset();
    }

    private double calculateHeadingHoldOmega() {

        double current = drivetrain.getPose().getRotation().getRadians();
        double error = MathUtil.angleModulus(snapTarget - current);

        double omega = headingPID.calculate(current, snapTarget);

        if (Math.abs(error) < Math.toRadians(Constants.RobotContainer.HEADING_HOLD_TOLERANCE_DEG)) {
            return 0.0;
        }

        return MathUtil.clamp(omega,
                -Constants.RobotContainer.MAX_ROT,
                Constants.RobotContainer.MAX_ROT);
    }

    /* ================= SUPPLIERS ================= */

    @SuppressWarnings("unused")
private DoubleSupplier driverX() {
        return () -> applyDeadband(driverController.getLeftY())
                * Constants.RobotContainer.DRIVER_TRANSLATION_INVERT
                * Constants.RobotContainer.MAX_SPEED;
    }

    @SuppressWarnings("unused")
private DoubleSupplier driverY() {
        return () -> applyDeadband(driverController.getLeftX())
                * Constants.RobotContainer.DRIVER_TRANSLATION_INVERT
                * Constants.RobotContainer.MAX_SPEED;
    }

    /* ================= HELPERS ================= */

    @SuppressWarnings("unused")
private Pose2d getAllianceOutpostPose() {
        return isBlueAlliance()
                ? Constants.RobotContainer.BLUE_OUTPOST
                : Constants.RobotContainer.RED_OUTPOST;
    }

    private boolean isBlueAlliance() {
        return AllianceUtil.isBlue();
    }

    private double applyDeadband(double value) {
        return Math.abs(value) < Constants.RobotContainer.DEADBAND ? 0.0 : value;
    }

    private double getDistanceToFuelHubMeters() {
        Translation2d hubCenter = FieldGeometry.getFuelHubCenter();
        double odometryDistance = drivetrain.getPose().getTranslation().getDistance(hubCenter);
        double nowSec = Timer.getFPGATimestamp();

        HubTagDistanceSample directHubTagDistance = getDirectHubTagDistanceSample();
        boolean usingDirectHubTagDistance = directHubTagDistance.isValid();
        boolean usingLatchedHubTagDistance = false;
        double preferredDirectDistance = directHubTagDistance.estimatedDistanceMeters();

        if (usingDirectHubTagDistance) {
            lastGoodHubTagDistanceMeters = preferredDirectDistance;
            lastGoodHubTagDistanceTimestampSec = nowSec;
        } else if (Double.isFinite(lastGoodHubTagDistanceMeters)
                && (nowSec - lastGoodHubTagDistanceTimestampSec) <= HUB_TAG_DISTANCE_LATCH_SEC) {
            preferredDirectDistance = lastGoodHubTagDistanceMeters;
            usingLatchedHubTagDistance = true;
        } else {
            lastGoodHubTagDistanceMeters = Double.NaN;
            lastGoodHubTagDistanceTimestampSec = Double.NEGATIVE_INFINITY;
        }

        double poseFallbackDistance = odometryDistance;
        String poseFallbackSource = "Odometry";
        int tagCount = 0;
        double avgTagDist = Double.NaN;

        LimelightHelpers.PoseEstimate visionEstimate =
            LimelightHelpers.getBotPoseEstimate_wpiBlue(Constants.Vision.Front.LIMELIGHT_NAME);
        tagCount = visionEstimate.tagCount;
        avgTagDist = visionEstimate.avgTagDist;

        int minTags = Math.max(1, Constants.ShooterTune.LIMELIGHT_HUB_MIN_TAGS_DEFAULT);
        double maxAvgTagDist = Math.max(0.0, Constants.ShooterTune.LIMELIGHT_HUB_MAX_AVG_TAG_DIST_DEFAULT);

        boolean poseFinite = Double.isFinite(visionEstimate.pose.getX())
            && Double.isFinite(visionEstimate.pose.getY());
        boolean passesTagCount = tagCount >= minTags;
        boolean passesAvgTagDistance = Double.isFinite(avgTagDist) && avgTagDist <= maxAvgTagDist;

        if (poseFinite && passesTagCount && passesAvgTagDistance) {
            double rawVisionDistance = visionEstimate.pose.getTranslation().getDistance(hubCenter);
            double alpha = MathUtil.clamp(
                Constants.ShooterTune.LIMELIGHT_HUB_DISTANCE_ALPHA_DEFAULT,
                0.0,
                1.0
            );

            if (Double.isFinite(filteredLimelightHubDistanceMeters)) {
                filteredLimelightHubDistanceMeters +=
                    alpha * (rawVisionDistance - filteredLimelightHubDistanceMeters);
            } else {
                filteredLimelightHubDistanceMeters = rawVisionDistance;
            }

            poseFallbackDistance = filteredLimelightHubDistanceMeters;
            poseFallbackSource = "LimelightPose";

            // Realtime dashboard publishing disabled to reduce loop overflows.
            // SmartDashboard.putNumber("AutoShoot/HubDistanceMetersVisionRaw", rawVisionDistance);
            // SmartDashboard.putNumber("AutoShoot/HubDistanceMetersVisionFiltered", filteredLimelightHubDistanceMeters);
        } else {
            filteredLimelightHubDistanceMeters = Double.NaN;
        }

        double selectedDistance = poseFallbackDistance;
        String source = poseFallbackSource;
        if (usingDirectHubTagDistance || usingLatchedHubTagDistance) {
            selectedDistance = preferredDirectDistance;
            source = usingLatchedHubTagDistance
                ? "LimelightHubTagLatched"
                : (directHubTagDistance.exactFromTagPair() ? "LimelightHubTagsDirect" : "LimelightHubTagDirect");
        }

        double hubTagLatchAgeSec = Double.isFinite(lastGoodHubTagDistanceTimestampSec)
            ? Math.max(0.0, nowSec - lastGoodHubTagDistanceTimestampSec)
            : Double.NaN;

        // Realtime dashboard publishing disabled to reduce loop overflows.
        // SmartDashboard.putString("AutoShoot/HubDistanceSource", source);
        // SmartDashboard.putNumber("AutoShoot/HubDistanceMetersOdom", odometryDistance);
        // SmartDashboard.putNumber("AutoShoot/LimelightTagCount", tagCount);
        // SmartDashboard.putNumber("AutoShoot/LimelightAvgTagDistMeters", avgTagDist);
        // SmartDashboard.putNumber(
        //     "AutoShoot/HubDistanceMetersDirectRaw",
        //     directHubTagDistance.estimatedDistanceMeters()
        // );
        // SmartDashboard.putNumber(
        //     "AutoShoot/HubDistanceMetersDirectAvgTag",
        //     directHubTagDistance.averageVisibleTagDistanceMeters()
        // );
        // SmartDashboard.putNumber(
        //     "AutoShoot/HubDistanceDirectVisibleTagCount",
        //     directHubTagDistance.visibleHubTagCount()
        // );
        // SmartDashboard.putBoolean(
        //     "AutoShoot/HubDistanceDirectExactFromPair",
        //     directHubTagDistance.exactFromTagPair()
        // );
        // SmartDashboard.putBoolean("AutoShoot/HubDistanceDirectLatched", usingLatchedHubTagDistance);
        // SmartDashboard.putNumber("AutoShoot/HubDistanceDirectLatchAgeSec", hubTagLatchAgeSec);
        // SmartDashboard.putNumber("AutoShoot/HubDistanceMetersSelected", selectedDistance);

        return selectedDistance;
    }

    private HubTagDistanceSample getDirectHubTagDistanceSample() {
        int[] hubTagIds = FieldGeometry.getFuelHubTagIds();
        double[] distancesByHubTag = new double[hubTagIds.length];
        double[] areasByHubTag = new double[hubTagIds.length];
        Arrays.fill(distancesByHubTag, Double.NaN);
        Arrays.fill(areasByHubTag, Double.NEGATIVE_INFINITY);

        for (LimelightHelpers.RawFiducial rawFiducial
                : LimelightHelpers.getRawFiducials(Constants.Vision.Front.LIMELIGHT_NAME)) {
            double rangeMeters = getRawFiducialRangeMeters(rawFiducial);
            if (!Double.isFinite(rangeMeters)) {
                continue;
            }

            for (int i = 0; i < hubTagIds.length; i++) {
                if (rawFiducial.id != hubTagIds[i]) {
                    continue;
                }

                if (!Double.isFinite(distancesByHubTag[i]) || rawFiducial.ta > areasByHubTag[i]) {
                    distancesByHubTag[i] = rangeMeters;
                    areasByHubTag[i] = rawFiducial.ta;
                }
                break;
            }
        }

        int visibleHubTagCount = 0;
        double firstDistance = Double.NaN;
        double secondDistance = Double.NaN;
        double totalDistance = 0.0;

        for (double tagDistanceMeters : distancesByHubTag) {
            if (!Double.isFinite(tagDistanceMeters) || tagDistanceMeters <= 0.0) {
                continue;
            }

            visibleHubTagCount++;
            totalDistance += tagDistanceMeters;
            if (!Double.isFinite(firstDistance)) {
                firstDistance = tagDistanceMeters;
            } else if (!Double.isFinite(secondDistance)) {
                secondDistance = tagDistanceMeters;
            }
        }

        if (visibleHubTagCount == 0) {
            return HubTagDistanceSample.EMPTY;
        }

        double averageVisibleTagDistanceMeters = totalDistance / visibleHubTagCount;
        if (visibleHubTagCount >= 2) {
            double halfTagSeparationMeters = getHubTagHalfSeparationMeters();
            double centerDistanceSquared =
                ((firstDistance * firstDistance) + (secondDistance * secondDistance)) / 2.0
                    - (halfTagSeparationMeters * halfTagSeparationMeters);

            if (Double.isFinite(centerDistanceSquared) && centerDistanceSquared > 0.0) {
                return new HubTagDistanceSample(
                    Math.sqrt(centerDistanceSquared),
                    averageVisibleTagDistanceMeters,
                    visibleHubTagCount,
                    true
                );
            }
        }

        double singleTagCenterOffsetMeters =
            Math.max(0.0, Constants.ShooterTune.HUB_SINGLE_TAG_CENTER_OFFSET_METERS_DEFAULT);

        return new HubTagDistanceSample(
            averageVisibleTagDistanceMeters + singleTagCenterOffsetMeters,
            averageVisibleTagDistanceMeters,
            visibleHubTagCount,
            false
        );
    }

    private double getRawFiducialRangeMeters(LimelightHelpers.RawFiducial rawFiducial) {
        if (Double.isFinite(rawFiducial.distToRobot) && rawFiducial.distToRobot > 0.0) {
            return rawFiducial.distToRobot;
        }

        if (Double.isFinite(rawFiducial.distToCamera) && rawFiducial.distToCamera > 0.0) {
            return rawFiducial.distToCamera;
        }

        return Double.NaN;
    }

    private double getHubTagHalfSeparationMeters() {
        int[] hubTagIds = FieldGeometry.getFuelHubTagIds();
        return FieldGeometry.FIELD_LAYOUT.getTagPose(hubTagIds[0])
            .map(tagPose -> tagPose.toPose2d().getTranslation().getDistance(FieldGeometry.getFuelHubCenter()))
            .orElse(0.0);
    }

    private double getDistanceBasedShootRPM() {
        double distanceMeters = getDistanceToFuelHubMeters();
        // Realtime dashboard publishing disabled to reduce loop overflows.
        // SmartDashboard.putNumber("AutoShoot/HubDistanceMeters", distanceMeters);
        return shooterFlywheel.getRecommendedRPMForDistanceMeters(distanceMeters);
    }

    private double getPresetShotRPM() {
        double presetRPM = Constants.ShooterTune.PRESET_SHOT_RPM_DEFAULT;
        // Realtime dashboard publishing disabled to reduce loop overflows.
        // SmartDashboard.putNumber("AutoShoot/PresetShotRPM", presetRPM);
        return presetRPM;
    }

    private double getShootCommandRPM() {
        boolean useDistanceRPM = Constants.ShooterTune.USE_DISTANCE_RPM_DEFAULT;

        if (useDistanceRPM) {
            return getDistanceBasedShootRPM();
        }

        return getPresetShotRPM();
    }

    private void registerPathPlannerNamedCommands() {
        NamedCommands.registerCommand("NoOp", Commands.none());

        // Safe starter durations for event-marker use.
        NamedCommands.registerCommand(
            "AutoIntakeForward1s",
            new RunIntakeForwardAutoCommand(intakeRoller).withTimeout(1.0)
        );
        NamedCommands.registerCommand(
            "AutoIntakeReverse1s",
            new RunIntakeReverseAutoCommand(intakeRoller).withTimeout(1.0)
        );
        NamedCommands.registerCommand(
            "AutoTimedShootFromDistance2p5s",
            buildTimedAutoShootFromDistance(2.5)
        );
        NamedCommands.registerCommand(
            "AutoShootFeedDistance2p5s",
            buildTimedAutoShootFromDistance(2.5)
        );
        NamedCommands.registerCommand(
            "AutoShootFeedFixed2p5s",
            buildTimedAutoShootAtRpm(Constants.RobotContainer.TEST_SHOOT_RPM, 2.5)
        );
        NamedCommands.registerCommand(
            "AutoShootFeedWhenReady5s",
            buildAutoShootFeedWhenReady(5.0)
        );
        NamedCommands.registerCommand(
            "AutoShootFeedWhenReady",
            buildAutoShootFeedWhenReady(5.0)
        );
        NamedCommands.registerCommand(
            "AutoSpinShooterPreset5s",
            buildSpinShooterAtPresetRpmAuto(5.0)
        );
        NamedCommands.registerCommand(
            "SpinShooterPreset5s",
            buildSpinShooterAtPresetRpmAuto(5.0)
        );
        NamedCommands.registerCommand(
            "AutoDistShootFeedCommand",
            buildAutoDistShootFeedAuto(2.5)
        );
        NamedCommands.registerCommand(
            "AutoDistShootFeed2p5s",
            buildAutoDistShootFeedAuto(2.5)
        );
        NamedCommands.registerCommand(
            "ShootFeedNoAlign",
            buildAutoDistShootFeedAuto(2.5)
        );
        NamedCommands.registerCommand(
            "AutoShootFeedNoAlign2p5s",
            buildAutoDistShootFeedAuto(2.5)
        );
        NamedCommands.registerCommand(
            "AlignToFuelHub",
            new AlignToFuelHubCommand(drivetrain).withTimeout(Constants.RobotContainer.FUEL_HUB_ALIGN_TIMEOUT_SEC)
        );
        NamedCommands.registerCommand(
            "AlignToFuelHubCommand",
            new AlignToFuelHubCommand(drivetrain).withTimeout(Constants.RobotContainer.FUEL_HUB_ALIGN_TIMEOUT_SEC)
        );
        NamedCommands.registerCommand(
            "AutoAlignFuelHubFieldCentric",
            buildAutoAlignFieldCentric(AutoAlignFieldCentric.AlignMode.FUEL_HUB)
        );
        NamedCommands.registerCommand(
            "AutoAlignOutpostFieldCentric",
            buildAutoAlignFieldCentric(AutoAlignFieldCentric.AlignMode.OUTPOST)
        );
        NamedCommands.registerCommand(
            "AutoShootThreeLowerFeed5s",
            buildShootThreeThenLowerArmAndFeedAuto(5.0)
        );
        NamedCommands.registerCommand(
            "ShootThreeThenLowerArmAndFeedCommand",
            buildShootThreeThenLowerArmAndFeedAuto(5.0)
        );
        NamedCommands.registerCommand(
            "AutoConveyorForward1s",
            new RunConveyorForwardAutoCommand(conveyor).withTimeout(1.0)
        );
        NamedCommands.registerCommand(
            "RunConveyorForwardAutoCommand",
            new RunConveyorForwardAutoCommand(conveyor).withTimeout(1.0)
        );
        NamedCommands.registerCommand(
            "AutoConveyorReverse1s",
            new RunConveyorReverseAutoCommand(conveyor).withTimeout(1.0)
        );
        // Teleop-equivalent command classes exposed for auton/event markers.
        NamedCommands.registerCommand(
            "AutoNudgeLatchDown",
            new NudgeClimberLatchCommand(climber, false)
        );
        NamedCommands.registerCommand(
            "AutoNudgeLatchUp",
            new NudgeClimberLatchCommand(climber, true)
        );
        NamedCommands.registerCommand(
            "AutoLatchDisengage",
            new SetClimberLatchCommand(climber, false)
        );
        NamedCommands.registerCommand(
            "AutoLatchEngage",
            new SetClimberLatchCommand(climber, true)
        );
        NamedCommands.registerCommand(
            "AutoIntakeRollerForward1s",
            new RunIntakeRollerAtRpmCommand(intakeRoller, 5000.0).withTimeout(1.0)
        );
        NamedCommands.registerCommand(
            "AutoIntakeRollerReverse1s",
            new RunIntakeRollerAtRpmCommand(intakeRoller, -3000.0).withTimeout(1.0)
        );
        NamedCommands.registerCommand(
            "AutoConveyorShoot1s",
            new RunConveyorPercentCommand(conveyor, Constants.RobotContainer.SHOOT_CONVEYOR_PERCENT)
                .withTimeout(1.0)
        );
        NamedCommands.registerCommand(
            "AutoSetIntakeArmTop",
            new SetIntakeArmPositionCommand(
                intakeArm,
                intakeArm::getTopSetpointDegrees
            )
        );
        NamedCommands.registerCommand(
            "AutoSetIntakeArmBottom",
            new SetIntakeArmPositionCommand(
                intakeArm,
                intakeArm::getBottomSetpointDegrees
            )
        );
        NamedCommands.registerCommand(
            "AutoSetIntakeArmBottom3s",
            Commands.sequence(
                new SetIntakeArmPositionCommand(
                    intakeArm,
                    intakeArm::getBottomSetpointDegrees
                ),
                Commands.waitSeconds(3.0)
            )
        );
        NamedCommands.registerCommand(
            "AutoRunClimberUp0p5s",
            new RunClimberFromTriggersCommand(
                climber,
                () -> 1.0,
                () -> 0.0,
                Constants.RobotContainer.CLIMBER_MAX_OUTPUT,
                Constants.RobotContainer.TRIGGER_DEADBAND
            ).withTimeout(0.5)
        );
        NamedCommands.registerCommand(
            "AutoRunClimberDown0p5s",
            new RunClimberFromTriggersCommand(
                climber,
                () -> 0.0,
                () -> 1.0,
                Constants.RobotContainer.CLIMBER_MAX_OUTPUT,
                Constants.RobotContainer.TRIGGER_DEADBAND
            ).withTimeout(0.5)
        );
        NamedCommands.registerCommand(
            "AutoManualIntakeArmUp0p5s",
            new ManualIntakeArmCommand(
                intakeArm,
                () -> -1.0,
                Constants.RobotContainer.DEADBAND,
                intakeArm::getManualSpeedScale
            ).withTimeout(0.5)
        );
        NamedCommands.registerCommand(
            "AutoManualIntakeArmDown0p5s",
            new ManualIntakeArmCommand(
                intakeArm,
                () -> 1.0,
                Constants.RobotContainer.DEADBAND,
                intakeArm::getManualSpeedScale
            ).withTimeout(0.5)
        );
        NamedCommands.registerCommand(
            "AutoClimberSequence",
            buildAutoClimberSequence()
        );
        NamedCommands.registerCommand(
            "TimedShootFromDistanceCommand",
            buildTimedAutoShootFromDistance(2.5)
        );
        NamedCommands.registerCommand(
            "AlignToClimbPostCommand",
            new AlignToClimbPostCommand(drivetrain, climbVision, ledSubsystem)
        );
        NamedCommands.registerCommand(
            "AutoClimberSequenceCommand",
            buildAutoClimberSequence()
        );
    }

    public Command getAutonomousCommand() {
        return autonomousChooser.getSelected();
    }

    public Command buildTimedAutoShootFromDistance(double durationSec) {
        return new TimedShootAndFeedWhenReadyCommand(
            shooterFlywheel,
            conveyor,
            this::getPresetShotRPM,
            durationSec
        );
    }

    public Command buildTimedAutoShootAtRpm(double rpm, double durationSec) {
        return new TimedShootAndFeedWhenReadyCommand(
            shooterFlywheel,
            conveyor,
            () -> rpm,
            durationSec
        );
    }

    public Command buildAutoShootFeedWhenReady(double durationSec) {
        return new AutoShootFeedWhenReadyCommand(
            shooterFlywheel,
            conveyor,
            this::getPresetShotRPM,
            durationSec
        );
    }

    public Command buildSpinShooterAtPresetRpmAuto(double durationSec) {
        return new SpinShooterAtRpmCommand(
            shooterFlywheel,
            this::getPresetShotRPM
        ).withTimeout(Math.max(0.0, durationSec));
    }

    public Command buildAutoDistShootFeedAuto(double durationSec) {
        return new AutoDistShootFeedCommand(
            shooterFlywheel,
            conveyor,
            this::getDistanceBasedShootRPM
        ).withTimeout(Math.max(0.0, durationSec));
    }

    public Command buildShootThreeThenLowerArmAndFeedAuto(double durationSec) {
        return new ShootThreeThenLowerArmAndFeedCommand(
            shooterFlywheel,
            conveyor,
            intakeArm,
            this::getShootCommandRPM
        ).withTimeout(Math.max(0.0, durationSec));
    }

    public Command buildAutoAlignFieldCentric(AutoAlignFieldCentric.AlignMode mode) {
        return new AutoAlignFieldCentric(drivetrain, mode)
            .withTimeout(Constants.RobotContainer.FIELD_CENTRIC_ALIGN_TIMEOUT_SEC);
    }

    public Command buildAutoClimberSequence() {
        return new AutoClimberSequenceCommand(climber);
    }

    public void updateTelemetry() {
        telemetry.telemeterize(drivetrain.getState());
    }

    public void setLedState(BlinkinLedSubsystem.LedState state) {
        ledSubsystem.setState(state);
    }

    public void setVisionOdometryEnabled(boolean enabled) {
        drivetrain.setVisionOdometryEnabled(enabled);
        SmartDashboard.putBoolean("Drive/VisionOdometryEnabled", enabled);
    }

    private SendableChooser<Command> configurePathPlannerAutonomous() {
        SendableChooser<Command> chooser = new SendableChooser<>();
        chooser.setDefaultOption("No Auto", Commands.none());

        try {
            RobotConfig robotConfig = RobotConfig.fromGUISettings();

            AutoBuilder.configure(
                drivetrain::getPose,
                pose -> {
                    if (pose == null) {
                        DriverStation.reportWarning(
                            "PathPlanner requested resetPose with null pose; skipping odometry reset.",
                            false
                        );
                        return;
                    }
                    SmartDashboard.putNumber("Auto/ResetPoseX", pose.getX());
                    SmartDashboard.putNumber("Auto/ResetPoseY", pose.getY());
                    SmartDashboard.putNumber("Auto/ResetPoseHeadingDeg", pose.getRotation().getDegrees());
                    SmartDashboard.putString("Auto/ResetPoseAlliance", AllianceUtil.getAllianceLabel());
                    SmartDashboard.putBoolean("Auto/ResetPoseFlipRed", AllianceUtil.isRed());
                    drivetrain.resetPose(pose);
                },
                () -> drivetrain.getState().Speeds,
                (speeds, feedforwards) -> drivetrain.setControl(
                    autoRequest
                        .withSpeeds(speeds)
                        .withWheelForceFeedforwardsX(feedforwards.robotRelativeForcesXNewtons())
                        .withWheelForceFeedforwardsY(feedforwards.robotRelativeForcesYNewtons())
                ),
                new PPHolonomicDriveController(
                    new PIDConstants(5.0, 0.0, 0.0),
                    new PIDConstants(5.0, 0.0, 0.1)
                ),
                robotConfig,
                AllianceUtil::isRed,
                drivetrain
            );

            List<String> autoNames = new ArrayList<>(AutoBuilder.getAllAutoNames());
            Collections.sort(autoNames);

            String preferredDefault = autoNames.contains("TEST")
                ? "TEST"
                : autoNames.contains("AutoShootThenHangLeftSide")
                    ? "AutoShootThenHangLeftSide"
                    : null;

            boolean addedAnyAuto = false;
            for (String autoName : autoNames) {
                try {
                    Command autoCommand = AutoBuilder.buildAuto(autoName);

                    if (!addedAnyAuto || autoName.equals(preferredDefault)) {
                        chooser.setDefaultOption(autoName, autoCommand);
                    } else {
                        chooser.addOption(autoName, autoCommand);
                    }
                    addedAnyAuto = true;
                } catch (RuntimeException autoEx) {
                    DriverStation.reportError(
                        "Skipping invalid PathPlanner auto '" + autoName + "': " + autoEx.getMessage(),
                        autoEx.getStackTrace()
                    );
                }
            }

            if (!addedAnyAuto) {
                DriverStation.reportError(
                    "No valid PathPlanner autos loaded. Keeping 'No Auto' fallback.",
                    false
                );
            }
        } catch (Exception ex) {
            DriverStation.reportError(
                "Failed to initialize PathPlanner autonomous: " + ex.getMessage(),
                ex.getStackTrace()
            );
        }

        SmartDashboard.putData("Auto Chooser", chooser);
        Shuffleboard.getTab("Autonomous")
            .add("Auto Chooser", chooser)
            .withWidget(BuiltInWidgets.kComboBoxChooser)
            .withPosition(0, 0)
            .withSize(4, 1);
        return chooser;
    }
}
