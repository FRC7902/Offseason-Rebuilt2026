package frc.robot.subsystems.shooter.hood;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Volts;

import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.FieldConstants;
import frc.robot.subsystems.swervedrive.SwerveDriveSubsystem;
import java.util.function.Supplier;
import yams.mechanisms.positional.Arm;
import yams.motorcontrollers.SmartMotorController;
import yams.motorcontrollers.SmartMotorControllerConfig;
import yams.motorcontrollers.remote.TalonFXWrapper;

/** The adjustable hood that sets the launch angle. It is automatically lowered under the trench. */
public class HoodSubsystem extends SubsystemBase {
  private static HoodSubsystem m_instance;

  private final TalonFX m_hoodMotor;
  private final SmartMotorControllerConfig m_motorConfig;
  private final SmartMotorController m_motor;
  private final Arm m_hood;

  private HoodSubsystem() {
    m_hoodMotor = new TalonFX(HoodConstants.CAN_ID);
    m_motorConfig = HoodConstants.SMC_CONFIG.withSubsystem(this);
    m_motor = new TalonFXWrapper(m_hoodMotor, HoodConstants.MOTOR, m_motorConfig);
    m_hood = new Arm(HoodConstants.ARM_CONFIG, m_motor);
  }

  /** Returns the single instance, creating it on first use. */
  public static HoodSubsystem getInstance() {
    if (m_instance == null) {
      m_instance = new HoodSubsystem();
    }
    return m_instance;
  }

  /**
   * Drives the hood open-loop at the given duty cycle. Useful for manual adjustment and as a safe
   * default command.
   *
   * @param dutyCycle Output fraction in [-1, 1]; positive moves the hood in the positive direction.
   * @return Command that runs while scheduled and stops when interrupted.
   */
  public Command setDutyCycle(double dutyCycle) {
    return m_hood.set(dutyCycle);
  }

  /**
   * Continuously drives the hood to a fixed angle using the closed-loop controller (see {@link
   * #setAngle(Supplier)}).
   *
   * @param angle Target angle. Must be within the configured soft limits.
   * @return Command that runs until interrupted.
   */
  public Command setAngle(Angle angle) {
    return setAngle(() -> angle);
  }

  /**
   * Continuously drives the hood toward the angle supplied on each scheduler cycle, unless the
   * robot is in a trench's hood safety zone, in which case the hood is forced to {@link
   * HoodConstants#MIN_ANGLE} so it clears the trench bridge overhead. Both the zone check and the
   * supplied angle are re-evaluated every cycle (via {@link yams.mechanisms.positional.Arm#run},
   * not {@code runTo}, which only samples a supplier once), so leaving the zone while this command
   * is still scheduled immediately resumes driving to the intended angle.
   *
   * <p><strong>Do not bypass this method to command the hood.</strong> Any code path that sets the
   * hood's closed-loop setpoint outside of {@link #setAngle(Angle)}/{@link #setAngle(Supplier)}
   * (e.g. calling {@code m_hood.runTo(...)} or {@code m_hood.run(...)} directly) skips the trench
   * safety check.
   *
   * @param angle Target angle. Must be within the configured soft limits.
   * @return Command that runs until interrupted.
   */
  public Command setAngle(Supplier<Angle> angle) {
    return m_hood.run(() -> isInTrenchSafetyZone() ? HoodConstants.MIN_ANGLE : angle.get());
  }

  /**
   * @return true if the robot's pose is inside a trench's hood safety zone, where the hood must be
   *     kept down to clear the trench bridge overhead
   */
  public boolean isInTrenchSafetyZone() {
    return FieldConstants.isInTrenchHoodSafetyZone(
        SwerveDriveSubsystem.getInstance().getPose().getTranslation());
  }

  /**
   * Stops the hood by disabling closed-loop control and commanding zero duty cycle.
   *
   * @return A one-shot command that stops the mechanism.
   */
  public Command stop() {
    return this.runOnce(() -> m_motor.stopClosedLoopController()).andThen(setDutyCycle(0));
  }

  /**
   * Runs a SysId routine on the hood mechanism. This command will run a series of quasistatic and
   * dynamic tests, logging the results to the Phoenix SignalLogger. The routine will stop the
   * closed-loop controller before starting and restart it after finishing.
   *
   * @return A command that runs the SysId routine.
   */
  public Command sysId() {
    final VoltageOut m_voltReq = new VoltageOut(0.0);

    final SysIdRoutine m_sysIdRoutine =
        new SysIdRoutine(
            new SysIdRoutine.Config(
                // The voltage ramp rate used for quasistatic test routines. Defaults to 1 volt
                // per second if left null.
                Volts.of(0.5).per(Seconds),
                // The step voltage output used for dynamic test routines. Defaults to 7 volts
                // if left null.
                Volts.of(0.5),
                // Safety timeout for the test routine commands. Defaults to 10 seconds if
                // left null.
                Seconds.of(3),
                // Log state with Phoenix SignalLogger class
                (state) -> SignalLogger.writeString("state", state.toString())),
            new SysIdRoutine.Mechanism(
                (volts) -> m_hoodMotor.setControl(m_voltReq.withOutput(volts.in(Volts))),
                null,
                this));

    Command group =
        Commands.print("Starting SysId!")
            .beforeStarting(Commands.runOnce(m_motor::stopClosedLoopController))
            .andThen(Commands.print("Running Quasistatic Forward."))
            .andThen(m_sysIdRoutine.quasistatic(SysIdRoutine.Direction.kForward))
            .andThen(Commands.print("Stopping Quasistatic Forward."))
            .andThen(Commands.waitSeconds(1))
            .andThen(Commands.print("Running Quasistatic Reverse."))
            .andThen(m_sysIdRoutine.quasistatic(SysIdRoutine.Direction.kReverse))
            .andThen(Commands.print("Stopping Quasistatic Reverse."))
            .andThen(Commands.waitSeconds(1))
            .andThen(Commands.print("Running Dynamic Forward."))
            .andThen(m_sysIdRoutine.dynamic(SysIdRoutine.Direction.kForward))
            .andThen(Commands.print("Stopping Dynamic Forward."))
            .andThen(Commands.waitSeconds(1))
            .andThen(Commands.print("Running Dynamic Reverse."))
            .andThen(m_sysIdRoutine.dynamic(SysIdRoutine.Direction.kReverse))
            .andThen(Commands.print("Stopping Dynamic Reverse."))
            .finallyDo(m_motor::startClosedLoopController)
            .andThen(Commands.print(getName() + " SysId test done."));

    return group.beforeStarting(() -> SignalLogger.start()).finallyDo(() -> SignalLogger.stop());
  }

  /**
   * @return true if an angle setpoint is active and the hood is within tolerance of it
   */
  public boolean isAtSetpoint() {
    return isAtSetpoint(getAngle());
  }

  /**
   * Same check as {@link Arm#isNear(Angle, Angle)} (current angle within tolerance of the
   * setpoint), but evaluated against an already-read angle so callers that also need the angle
   * don't refresh the position signal twice, and without allocating a throwaway Trigger.
   */
  private boolean isAtSetpoint(Angle currentAngle) {
    return m_hood
        .getMechanismSetpoint()
        .map(setpoint -> currentAngle.isNear(setpoint, HoodConstants.TOLERANCE))
        .orElse(false);
  }

  /**
   * @return measured hood angle
   */
  public Angle getAngle() {
    return m_hood.getAngle();
  }

  /**
   * @return active setpoint, or the minimum angle if there is none
   */
  public Angle getAngleSetpoint() {
    return m_hood.getMechanismSetpoint().orElse(HoodConstants.MIN_ANGLE);
  }

  /**
   * 3D pose of the hood for visualization, mounted on the turret.
   *
   * @param turretPose current 3D pose of the turret
   */
  public Pose3d getPose3d(Pose3d turretPose) {
    return turretPose.transformBy(
        new Transform3d(
            Units.Inches.of(4.559248).in(Units.Meters),
            0.0,
            Units.Inches.of(4.339886).in(Units.Meters),
            new Rotation3d(0.0, getAngle().minus(HoodConstants.MIN_ANGLE).in(Units.Radians), 0.0)));
  }

  /**
   * @return true if the hood is on target and not forced down by the trench zone
   */
  public boolean isHoodReadyToShoot() {
    return isAtSetpoint() && !isInTrenchSafetyZone();
  }

  /** Publishes this mechanism's state to the dashboard. */
  @Override
  public void periodic() {
    // Library telemetry is skipped on a real field to save loop time and bandwidth. Checked live
    // because the FMS is not yet attached when the mechanism configs are built.
    if (!DriverStation.isFMSAttached()) {
      m_hood.updateTelemetry();
    }

    // Backstop for when no command is actively driving the hood (e.g. a setpoint left over from
    // before the robot entered the zone, or the hood never having been commanded this match).
    // Subsystem periodic() runs before command execute() each cycle, so an active setAngle()
    // command still wins the tug-of-war on its own via the same isInTrenchSafetyZone() check;
    // this only takes over when nothing else is writing a setpoint this cycle.
    boolean inTrenchSafetyZone = isInTrenchSafetyZone();
    if (inTrenchSafetyZone) {
      m_hood.setMechanismPositionSetpoint(HoodConstants.MIN_ANGLE);
    }

    // Read the angle once and use it for both published values.
    Angle angle = getAngle();

    SmartDashboard.putNumber("HoodMech/setpoint (deg)", getAngleSetpoint().in(Degrees));
    SmartDashboard.putNumber("HoodMech/position (deg)", angle.in(Degrees));

    SmartDashboard.putBoolean("HoodMech/isAtSetpoint", isAtSetpoint(angle));
    SmartDashboard.putBoolean("HoodMech/isInTrenchSafetyZone", inTrenchSafetyZone);
  }

  /** Advances the physics simulation. */
  @Override
  public void simulationPeriodic() {
    m_hood.simIterate();
  }
}
