// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.subsystems.shooter.launch_calculator.LaunchCalculator;
import frc.robot.subsystems.swervedrive.SwerveDriveSubsystem;
import frc.robot.utils.AutoHelper;

/**
 * Top-level robot lifecycle. WPILib calls these methods as the robot changes mode, and the
 * *Periodic methods every 20 ms.
 *
 * <p>Almost all behavior is command-based and wired up in {@link RobotContainer}.
 */
public class Robot extends TimedRobot {
  private Command m_autonomousCommand;

  private final RobotContainer m_robotContainer;

  public Robot() {
    m_robotContainer = new RobotContainer();
  }

  /**
   * Runs every loop in every mode. The scheduler polls button triggers, runs subsystem periodic()
   * methods and executes commands.
   */
  @Override
  public void robotPeriodic() {
    CommandScheduler.getInstance().run();

    // Publish the aim point (robot pose after lead compensation) for AdvantageScope, on the real
    // robot too, so aim jitter can be compared against the odometry pose.
    LaunchCalculator.getInstance().publishLookaheadRobotPose();

    // The launch solution is cached for one loop so every consumer sees the same values. Clear it
    // so the next loop calculates a fresh one.
    LaunchCalculator.getInstance().clearLaunchingParameters();
  }

  @Override
  public void disabledInit() {}

  /**
   * While disabled, publishes a preview of the selected autonomous path so the drive team can check
   * it on the dashboard before the match.
   */
  @Override
  public void disabledPeriodic() {
    String selectedAutoName = m_robotContainer.getAutonomousCommand().getName();

    // "Do Nothing" is Commands.none(), whose name is "InstantCommand". It has no path file to
    // preview.
    if (!selectedAutoName.equals("InstantCommand")) {
      AutoHelper.publishAutoPath(selectedAutoName);
    }
  }

  @Override
  public void disabledExit() {}

  /** Resets the mechanisms, then starts the selected autonomous routine. */
  @Override
  public void autonomousInit() {
    teleopAndAutonomousInit();
    m_autonomousCommand = m_robotContainer.getAutonomousCommand();

    if (m_autonomousCommand != null) {
      CommandScheduler.getInstance().schedule(m_autonomousCommand);
    }

    // Note: this runs after the auto has been scheduled, so it overrides the heading from the
    // auto's starting pose with 0 (blue) or 180 (red) degrees.
    SwerveDriveSubsystem.getInstance().zeroGyroWithAlliance();
  }

  @Override
  public void autonomousPeriodic() {}

  @Override
  public void autonomousExit() {}

  /** Resets the mechanisms and makes sure the autonomous routine is no longer running. */
  @Override
  public void teleopInit() {
    teleopAndAutonomousInit();

    if (m_autonomousCommand != null) {
      m_autonomousCommand.cancel();
    }
  }

  @Override
  public void teleopPeriodic() {}

  @Override
  public void teleopExit() {}

  /** Cancels every running command so test mode starts from a clean state. */
  @Override
  public void testInit() {
    CommandScheduler.getInstance().cancelAll();
  }

  @Override
  public void testPeriodic() {}

  @Override
  public void testExit() {}

  /** Setup shared by the start of both autonomous and teleop. */
  private void teleopAndAutonomousInit() {
    // TODO: Re-enable this once limit switches are tested
    // Check the linear intake position and set the encoder position accordingly
    // m_robotContainer.calibrateLinearIntakePosition();

    CommandScheduler.getInstance().schedule(m_robotContainer.stopAllSubsystems());

    // Spin the flywheel up to its default RPM so it is already close to speed for the first shot.
    CommandScheduler.getInstance().schedule(m_robotContainer.setFlywheelDefaultSpeed());
  }

  /**
   * Simulation only: publishes 3D component poses and launch calculator debug values.
   *
   * <p>This runs after robotPeriodic() has cleared the launch cache, so the solution calculated
   * here is also the one the next loop's commands will see.
   */
  @Override
  public void simulationPeriodic() {
    m_robotContainer.publishComponentPoses();
    SmartDashboard.putBoolean("passing", LaunchCalculator.getInstance().getParameters().passing());
  }
}
