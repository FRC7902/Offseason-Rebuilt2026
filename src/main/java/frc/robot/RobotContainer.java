// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArrayPublisher;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.ConditionalCommand;
import edu.wpi.first.wpilibj2.command.button.CommandPS5Controller;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.subsystems.indexer.IndexerSystem;
import frc.robot.subsystems.indexer.belt.IndexerBeltSubsystem;
import frc.robot.subsystems.indexer.feeder.FeederSubsystem;
import frc.robot.subsystems.indexer.roller_floor.RollerFloorSubsystem;
import frc.robot.subsystems.indexer.vertical_roller.VerticalRollerSubsystem;
import frc.robot.subsystems.intake.IntakeSystem;
import frc.robot.subsystems.intake.linear.LinearIntakeSubsystem;
import frc.robot.subsystems.intake.roller.IntakeRollerSubsystem;
import frc.robot.subsystems.shooter.ShooterSystem;
import frc.robot.subsystems.shooter.flywheel.FlywheelSubsystem;
import frc.robot.subsystems.shooter.hood.HoodSubsystem;
import frc.robot.subsystems.shooter.launch_calculator.LaunchCalculator;
import frc.robot.subsystems.shooter.turret.TurretSubsystem;
import frc.robot.subsystems.swervedrive.SwerveDriveConstants;
import frc.robot.subsystems.swervedrive.SwerveDriveSubsystem;
import java.util.function.BooleanSupplier;
import swervelib.SwerveInputStream;

/**
 * Builds the robot: creates the subsystems, registers the named commands used by PathPlanner autos,
 * fills the auto chooser and binds the driver controller.
 *
 * <p>Driver controls (PS5):
 *
 * <ul>
 *   <li>Left stick: translate. Right stick X: rotate.
 *   <li>L2: intake. R2: auto-aim and shoot. Both can be held together.
 *   <li>R1: manual shot with fixed turret, hood and flywheel settings.
 *   <li>L1: outtake.
 *   <li>Square / Cross: fast / normal drive speed.
 *   <li>D-pad left / right: turret aim offset. D-pad up / down: flywheel speed offset.
 *   <li>Triangle: reset both offsets.
 *   <li>Options: zero the gyro. Create: hold to center the swerve modules.
 * </ul>
 */
public class RobotContainer {

  private final CommandPS5Controller m_driverController;

  private final IndexerSystem m_indexerSystem;
  private final IntakeSystem m_intakeSystem;
  public final ShooterSystem m_shooterSystem;

  private final LinearIntakeSubsystem m_linearIntakeSubsystem;
  private final HoodSubsystem m_hoodSubsystem;
  private final TurretSubsystem m_turretSubsystem;
  private final FlywheelSubsystem m_flywheelSubsystem;

  private final SwerveDriveSubsystem m_swerveDriveSubsystem;

  // Shapes a stick axis with a power curve, keeping its sign: finer control near the center, full
  // speed still available at the edge.
  private double applyDriverTranslationStickCurve(double input) {
    return Math.copySign(
        Math.pow(Math.abs(input), SwerveDriveConstants.DRIVER_TRANSLATION_STICK_CURVE_EXPONENT),
        input);
  }

  // Both axes are negated to convert controller directions into WPILib field directions.
  private double getCurvedDriverLeftX() {
    return applyDriverTranslationStickCurve(-m_driverController.getLeftX());
  }

  private double getCurvedDriverLeftY() {
    return applyDriverTranslationStickCurve(-m_driverController.getLeftY());
  }

  // Drive input variants. Each turns stick input into chassis speeds with different scaling.
  SwerveInputStream driveAngularVelocity;
  SwerveInputStream driveFastAngularVelocity;
  SwerveInputStream driveSlowAngularVelocity;
  SwerveInputStream drivePassingSlowAngularVelocity;
  SwerveInputStream driveDirectAngle;

  // Drive commands built from the input streams above.
  Command driveFieldOrientedAngularVelocity;
  ConditionalCommand driveSlowFieldOrientedAngularVelocity;
  Command driveFieldOrientedDirectAngle;

  // 3D mechanism poses for visualization.
  private final StructArrayPublisher<Pose3d> posesPublisher;

  // Autonomous selector shown on the dashboard.
  private final SendableChooser<Command> autoChooser;

  public RobotContainer() {

    m_driverController = new CommandPS5Controller(Constants.DRIVER_CONTROLLER_PORT);

    /*
     * Swerve drive subsystem and input streams
     */
    m_swerveDriveSubsystem = SwerveDriveSubsystem.getInstance();
    // Base stream: left stick translates, right stick X sets turn rate. The other streams are
    // copies of this one with different settings.
    driveAngularVelocity =
        SwerveInputStream.of(
                m_swerveDriveSubsystem.getSwerveDrive(),
                this::getCurvedDriverLeftY,
                this::getCurvedDriverLeftX)
            .withControllerRotationAxis(() -> m_driverController.getRightX() * -1)
            .deadband(Constants.DRIVER_CONTROLLER_DEADBAND)
            .scaleTranslation(SwerveDriveConstants.NORMAL_SPEED_MULTIPLIER)
            .allianceRelativeControl(true);
    driveFastAngularVelocity =
        driveAngularVelocity.copy().scaleTranslation(SwerveDriveConstants.FAST_SPEED_MULTIPLIER);
    driveSlowAngularVelocity =
        driveAngularVelocity
            .copy()
            .scaleTranslation(SwerveDriveConstants.SLOW_MODE_TRANSLATION_SCALE)
            .scaleRotation(SwerveDriveConstants.SLOW_MODE_ROTATION_SCALE);
    drivePassingSlowAngularVelocity =
        driveAngularVelocity
            .copy()
            .scaleTranslation(SwerveDriveConstants.PASSING_SLOW_MODE_TRANSLATION_SCALE)
            .scaleRotation(SwerveDriveConstants.PASSING_SLOW_MODE_ROTATION_SCALE);
    // Alternative scheme where the right stick points at a target heading. Not bound to any button.
    driveDirectAngle =
        driveAngularVelocity
            .copy()
            .withControllerHeadingAxis(m_driverController::getRightX, m_driverController::getRightY)
            .headingWhile(true);
    // Default teleop drive. The speed mode is read every loop, so Square / Cross take effect
    // immediately.
    driveFieldOrientedAngularVelocity =
        m_swerveDriveSubsystem.driveFieldOriented(
            () ->
                m_swerveDriveSubsystem.getSpeedMode()
                    ? driveFastAngularVelocity.get()
                    : driveAngularVelocity.get());

    // Slowed driving used while shooting. Passing allows more speed than hub shots. The choice is
    // made when the command starts, not continuously.
    driveSlowFieldOrientedAngularVelocity =
        new ConditionalCommand(
            m_swerveDriveSubsystem.driveFieldOriented(drivePassingSlowAngularVelocity),
            m_swerveDriveSubsystem.driveFieldOriented(driveSlowAngularVelocity),
            () -> LaunchCalculator.getInstance().getParameters().passing());

    driveFieldOrientedDirectAngle = m_swerveDriveSubsystem.driveFieldOriented(driveDirectAngle);

    // Publish the poses of the components to NetworkTables for visualization in 3D
    posesPublisher =
        NetworkTableInstance.getDefault()
            .getStructArrayTopic("/3D/ComponentPoses", Pose3d.struct)
            .publish();

    // TODO: Enable data logging once USB stick is connected
    // Start data logging
    // DataLogManager.start();
    // Include DriverStation data in the log
    // DriverStation.startDataLog(DataLogManager.getLog());

    // Mechanism subsystems, plus the "system" classes that coordinate several of them.
    m_linearIntakeSubsystem = LinearIntakeSubsystem.getInstance();
    m_hoodSubsystem = HoodSubsystem.getInstance();
    m_turretSubsystem = TurretSubsystem.getInstance();
    m_flywheelSubsystem = FlywheelSubsystem.getInstance();

    m_indexerSystem =
        new IndexerSystem(
            IndexerBeltSubsystem.getInstance(),
            FeederSubsystem.getInstance(),
            RollerFloorSubsystem.getInstance(),
            VerticalRollerSubsystem.getInstance());
    m_intakeSystem =
        new IntakeSystem(LinearIntakeSubsystem.getInstance(), IntakeRollerSubsystem.getInstance());
    m_shooterSystem =
        new ShooterSystem(
            FlywheelSubsystem.getInstance(),
            HoodSubsystem.getInstance(),
            TurretSubsystem.getInstance());

    // Commands that PathPlanner autos refer to by name. The names must match the .auto files, and
    // they must be registered before the auto chooser is built.
    NamedCommands.registerCommand("extendAndIntake", m_intakeSystem.extendAndIntake());
    NamedCommands.registerCommand("stopIntake", m_intakeSystem.stop());
    NamedCommands.registerCommand("feedFuel", m_indexerSystem.feedFuel());
    NamedCommands.registerCommand("storeFuel", m_indexerSystem.storeFuel());
    NamedCommands.registerCommand("aimAndShoot", m_shooterSystem.aimAndShoot());
    NamedCommands.registerCommand("stopShooter", m_shooterSystem.stop());
    NamedCommands.registerCommand("shuffleFeed", shuffleAndFeedFuel());

    // Lists every auto found in the deploy directory.
    autoChooser = AutoBuilder.buildAutoChooser();
    SmartDashboard.putData("Auto Chooser", autoChooser);
    autoChooser.setDefaultOption("Do Nothing", Commands.none());

    configureBindings();
  }

  /**
   * @return command that brings the flywheel to its default speed, then ends
   */
  public Command setFlywheelDefaultSpeed() {
    return m_shooterSystem.flywheelDefaultSpeed();
  }

  /**
   * Feeds fuel to the shooter while shuffling the intake to push fuel inward. The intake rollers
   * are stopped.
   *
   * @return command that runs until interrupted
   */
  public Command shuffleAndFeedFuel() {
    return Commands.parallel(
        m_intakeSystem.getShuffleCommand().alongWith(m_indexerSystem.feedFuel()),
        IntakeRollerSubsystem.getInstance().stop());
  }

  /**
   * Connects the driver controller to commands.
   *
   * <p>onTrue starts a command once when the condition becomes true. whileTrue also cancels it when
   * the condition becomes false.
   *
   * <p>Registration order matters: if two bindings fire in the same loop and need the same
   * subsystem, the one registered later wins. Manual shoot relies on this, so do not reorder these
   * blocks.
   */
  private void configureBindings() {

    m_swerveDriveSubsystem.setDefaultCommand(driveFieldOrientedAngularVelocity);

    // L2 and R2 are analog, so convert them into pressed / not pressed.
    BooleanSupplier isL2PastThreshold =
        () -> m_driverController.getL2Axis() > Constants.DRIVER_CONTROLLER_TRIGGER_THRESHOLD;
    BooleanSupplier isR2PastThreshold =
        () -> m_driverController.getR2Axis() > Constants.DRIVER_CONTROLLER_TRIGGER_THRESHOLD;

    Trigger intakeTrigger = new Trigger(isL2PastThreshold);
    Trigger shootTrigger = new Trigger(isR2PastThreshold);

    m_driverController
        .options()
        .onTrue((Commands.runOnce(m_swerveDriveSubsystem::zeroGyroWithAlliance)));
    m_driverController.create().whileTrue(m_swerveDriveSubsystem.centerModulesCommand());

    // ---- Auto-aim shooting: the four combinations of L2 (intake) and R2 (shoot) ----
    // Neither intake button nor shoot button is pressed
    intakeTrigger
        .negate()
        .and(shootTrigger.negate())
        .onTrue(m_intakeSystem.stop()) // Stop intaking
        .onTrue(m_shooterSystem.stop()) // Stop shooting
        .onTrue(m_indexerSystem.stop()); // Stop indexing

    // Shoot button is pressed, but intake button is not pressed
    intakeTrigger
        .negate()
        .and(shootTrigger)
        .onTrue(m_shooterSystem.aimAndShoot()) // Aim and shoot
        .onTrue(
            Commands.sequence(
                // Wait until it is safe to feed, with a timeout so a missed tolerance cannot block
                // the shot. Passing waits for the whole shooter (up to 2 s); hub shots only wait
                // for the turret (up to 1 s).
                new ConditionalCommand(
                    Commands.waitUntil(m_shooterSystem::isShooterReady).withTimeout(2),
                    Commands.waitUntil(m_shooterSystem::isTurretReady).withTimeout(1),
                    () -> LaunchCalculator.getInstance().getParameters().passing()),
                Commands.parallel(
                    m_intakeSystem.getShuffleCommand(),
                    m_indexerSystem.feedFuel(), // Feed fuel to shooter
                    IntakeRollerSubsystem.getInstance().stop())))
        .whileTrue(driveSlowFieldOrientedAngularVelocity);

    // Intake button is pressed, but shoot button is not pressed
    intakeTrigger
        .and(shootTrigger.negate())
        .onTrue(m_intakeSystem.extendAndIntake()) // Extend and intake
        .onTrue(m_shooterSystem.stop()) // Stop shooting
        .onTrue(m_indexerSystem.storeFuel()); // Funnel fuel inside indexer

    // Both intake button and shoot button are pressed
    intakeTrigger
        .and(shootTrigger)
        .onTrue(m_intakeSystem.extendAndIntake()) // Extend and intake
        .onTrue(m_shooterSystem.aimAndShoot()) // Aim and shoot
        .onTrue(
            Commands.sequence(
                new ConditionalCommand(
                    Commands.waitUntil(m_shooterSystem::isShooterReady).withTimeout(2),
                    Commands.waitUntil(m_shooterSystem::isTurretReady).withTimeout(1),
                    () -> LaunchCalculator.getInstance().getParameters().passing()),
                m_indexerSystem.feedFuel())) // Feed fuel to shooter
        .whileTrue(driveSlowFieldOrientedAngularVelocity);

    // ---- Manual shooting: combinations of L2 (intake) and R1, only while R2 is released ----
    Trigger manualShootTrigger = m_driverController.R1();

    // Neither intake button nor manual shoot button is pressed
    intakeTrigger
        .negate()
        .and(manualShootTrigger.negate())
        .and(shootTrigger.negate())
        .onTrue(m_intakeSystem.stop()) // Stop intaking
        .onTrue(m_shooterSystem.stop()) // Stop shooting
        .onTrue(m_indexerSystem.stop()); // Stop indexing

    // manual Shoot button is pressed, but intake button is not pressed
    intakeTrigger
        .negate()
        .and(manualShootTrigger)
        .and(shootTrigger.negate())
        .onTrue(m_shooterSystem.manualAimAndShoot()) // Aim and shoot
        .onTrue(shuffleAndFeedFuel())
        .whileTrue(driveSlowFieldOrientedAngularVelocity);

    // Intake button is pressed, but manual shoot button is not pressed
    intakeTrigger
        .and(manualShootTrigger.negate())
        .and(shootTrigger.negate())
        .onTrue(m_intakeSystem.extendAndIntake()) // Extend and intake
        .onTrue(m_shooterSystem.stop()) // Stop shooting
        .onTrue(m_indexerSystem.storeFuel()); // Funnel fuel inside indexer

    // Both intake button and manual shoot button are pressed
    intakeTrigger
        .and(manualShootTrigger)
        .and(shootTrigger.negate())
        .onTrue(m_intakeSystem.extendAndIntake()) // Extend and intake
        .onTrue(m_shooterSystem.manualAimAndShoot()) // Aim and shoot
        .onTrue(m_indexerSystem.feedFuel()) // Feed fuel to shooter
        .whileTrue(driveSlowFieldOrientedAngularVelocity);

    // ---- Outtake (L1) ----
    Trigger outtakeTrigger = m_driverController.L1();

    outtakeTrigger
        .onTrue(m_intakeSystem.extendAndOuttake())
        .onTrue(m_indexerSystem.reverseRollerFloor());

    outtakeTrigger.onFalse(m_intakeSystem.stop()).onFalse(m_indexerSystem.stop());
    /*
     * Manual driving for swerve tuning
     */

    // m_driverController.povUp().whileTrue(m_swerveDriveSubsystem.driveForward());
    // m_driverController.povDown().whileTrue(m_swerveDriveSubsystem.driveBackward());
    // m_driverController.povLeft().whileTrue(m_swerveDriveSubsystem.driveLeft());
    // m_driverController.povRight().whileTrue(m_swerveDriveSubsystem.driveRight());

    // Driver trim for the turret aim (left / right) and flywheel speed (up / down).
    m_driverController.povLeft().onTrue(m_turretSubsystem.moveTurretOffsetLeft());
    m_driverController.povRight().onTrue(m_turretSubsystem.moveTurretOffsetRight());
    m_driverController.povUp().onTrue(m_flywheelSubsystem.increaseFlywheelOffsetSpeed());
    m_driverController.povDown().onTrue(m_flywheelSubsystem.decreaseFlywheelOffsetSpeed());

    // Drive speed: Square = fast, Cross = normal.
    m_driverController.square().onTrue(m_swerveDriveSubsystem.setSpeedCommand(true));
    m_driverController.cross().onTrue(m_swerveDriveSubsystem.setSpeedCommand(false));

    m_driverController
        .triangle()
        .onTrue(m_turretSubsystem.resetTurretOffset())
        .onTrue(m_flywheelSubsystem.resetFlywheelOffset());
  }

  /**
   * @return the autonomous routine currently selected on the dashboard
   */
  public Command getAutonomousCommand() {
    return autoChooser.getSelected();
  }

  /**
   * Publishes the 3D pose of each moving mechanism. The array order must match the component order
   * in the visualizer; the final empty pose is a placeholder.
   */
  public void publishComponentPoses() {
    Pose3d turretPose = m_turretSubsystem.getPose3d();
    Pose3d hoodPose = m_hoodSubsystem.getPose3d(turretPose);
    Pose3d linearIntakePose = m_linearIntakeSubsystem.getPose3d();

    posesPublisher.set(new Pose3d[] {linearIntakePose, turretPose, hoodPose, new Pose3d()});
  }

  /**
   * Sets the linear intake encoder from whichever limit switch is pressed. Does nothing if none is.
   * Not currently called (see the TODO in Robot).
   */
  public void calibrateLinearIntakePosition() {
    boolean leftExtended = m_linearIntakeSubsystem.getLeftExtendedLimitSwitch();
    boolean rightExtended = m_linearIntakeSubsystem.getRightExtendedLimitSwitch();
    boolean leftRetracted = m_linearIntakeSubsystem.getLeftRetractedLimitSwitch();
    boolean rightRetracted = m_linearIntakeSubsystem.getRightRetractedLimitSwitch();

    if (leftExtended || rightExtended) {
      m_linearIntakeSubsystem.setEncoderPositionExtended();
    } else if (leftRetracted || rightRetracted) {
      m_linearIntakeSubsystem.setEncoderPositionRetracted();
    }
  }

  /**
   * @return command that puts the intake, shooter and indexer into their idle states
   */
  public Command stopAllSubsystems() {
    return Commands.parallel(
        Commands.sequence(
            m_intakeSystem.extend().withTimeout(1),
            m_intakeSystem.stop()), // First extend the intake all the way to deploy kicker bar
        m_shooterSystem.stop(),
        m_indexerSystem.stop());
  }
}
