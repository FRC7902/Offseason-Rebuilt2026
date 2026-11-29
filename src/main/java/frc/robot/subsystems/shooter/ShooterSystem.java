package frc.robot.subsystems.shooter;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.shooter.flywheel.FlywheelConstants;
import frc.robot.subsystems.shooter.flywheel.FlywheelSubsystem;
import frc.robot.subsystems.shooter.hood.HoodConstants;
import frc.robot.subsystems.shooter.hood.HoodSubsystem;
import frc.robot.subsystems.shooter.launch_calculator.LaunchCalculator;
import frc.robot.subsystems.shooter.turret.TurretConstants;
import frc.robot.subsystems.shooter.turret.TurretSubsystem;

/**
 * Coordinates the flywheel, hood and turret. The turret aims continuously by default; the hood and
 * flywheel only follow the aim solution while shooting.
 */
public class ShooterSystem extends SubsystemBase {
  private final FlywheelSubsystem m_flywheel;
  private final HoodSubsystem m_hood;
  private final TurretSubsystem m_turret;

  public ShooterSystem(FlywheelSubsystem flywheel, HoodSubsystem hood, TurretSubsystem turret) {
    m_flywheel = flywheel;
    m_hood = hood;
    m_turret = turret;

    // Track the target whenever nothing else is using the turret.
    m_turret.setDefaultCommand(aimTurret());
  }

  /**
   * Continuously sets the hood angle and flywheel speed from the launch calculator. The turret is
   * handled by its default command.
   *
   * @return command that runs until interrupted
   */
  public Command aimAndShoot() {
    final var launchCalculator = LaunchCalculator.getInstance();

    return Commands.parallel(
        m_hood.setAngle(() -> launchCalculator.getParameters().hoodAngle()),
        m_flywheel.setVelocity(() -> launchCalculator.getParameters().flywheelSpeed()));
  }

  /**
   * Shoots with fixed default turret, hood and flywheel settings, ignoring the launch calculator.
   *
   * @return command that runs until interrupted
   */
  public Command manualAimAndShoot() {
    return Commands.parallel(
        // Turret angle is set repeatedly to override the turret's default command
        m_turret.setAngle(TurretConstants.DEFAULT_ANGLE).repeatedly(),
        m_hood.setAngle(HoodConstants.DEFAULT_ANGLE),
        m_flywheel.setVelocity(FlywheelConstants.DEFAULT_RPM));
  }

  /**
   * @return command that brings the flywheel to its idle speed, then ends
   */
  public Command flywheelDefaultSpeed() {
    return m_flywheel.setVelocity(FlywheelConstants.DEFAULT_RPM);
  }

  /**
   * Creates a command that sets the turret angle based on the current launch calculator parameters.
   *
   * @return command that indefinitely aims the turret to the calculated target angle
   */
  public Command aimTurret() {
    return Commands.run(
        () ->
            m_turret.setAngleSetpoint(LaunchCalculator.getInstance().getParameters().turretAngle()),
        m_turret);
  }

  /**
   * Returns whether the shooter is ready to fire based on flywheel speed, hood angle, and turret
   * alignment.
   *
   * @return true if the flywheel is at speed, the hood is at the target angle, and the turret is
   *     aimed correctly
   */
  public boolean isShooterReady() {
    return m_flywheel.isAtSetpoint() && m_hood.isHoodReadyToShoot() && m_turret.isAtSetpoint();
  }

  /**
   * @return true if the turret is on target
   */
  public boolean isTurretReady() {
    return m_turret.isAtSetpoint();
  }

  /**
   * @return command that spins the flywheel backward at 25% output
   */
  public Command reverseFlywheel() {
    return m_flywheel.setDutyCycle(-0.25);
  }

  /**
   * Returns the shooter to idle: flywheel at its default speed and hood fully lowered. The turret
   * is not affected and keeps aiming.
   *
   * @return command that runs until interrupted
   */
  public Command stop() {
    // TODO: Change behaviour to slow flyweheel down to default speed, and lower hood to safe angle
    return Commands.parallel(
        m_flywheel.setVelocity(FlywheelConstants.DEFAULT_RPM),
        m_hood.setAngle(HoodConstants.MIN_ANGLE));
  }

  @Override
  public void periodic() {
    SmartDashboard.putBoolean("ShooterSystem/isShooterReady", isShooterReady());
  }
}
