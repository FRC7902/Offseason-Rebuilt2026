package frc.robot.subsystems.shooter.flywheel;

import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.Second;
import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Volts;

import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import java.util.function.Supplier;
import yams.mechanisms.velocity.FlyWheel;
import yams.motorcontrollers.SmartMotorController;
import yams.motorcontrollers.SmartMotorControllerConfig;
import yams.motorcontrollers.remote.TalonFXWrapper;

/**
 * The shooter flywheel: a leader and a follower motor. The driver can trim the target speed with
 * {@link #flywheelOffset}.
 */
public class FlywheelSubsystem extends SubsystemBase {
  private static FlywheelSubsystem m_instance;

  private final TalonFX m_flywheelLeaderMotor;
  private final TalonFX m_flywheelFollowerMotor;
  private final SmartMotorControllerConfig m_leaderMotorConfig;
  private final SmartMotorControllerConfig m_followerMotorConfig;
  private final SmartMotorController m_leaderMotor;
  private final SmartMotorController m_followerMotor;
  private final FlyWheel m_flywheel;

  // Driver trim added to the calculated shot speed.
  public AngularVelocity flywheelOffset;

  private FlywheelSubsystem() {
    m_flywheelLeaderMotor = new TalonFX(FlywheelConstants.LEADER_CAN_ID);
    m_flywheelFollowerMotor = new TalonFX(FlywheelConstants.FOLLOWER_CAN_ID);
    m_leaderMotorConfig = FlywheelConstants.LEADER_SMC_CONFIG.withSubsystem(this);
    m_followerMotorConfig = FlywheelConstants.FOLLOWER_SMC_CONFIG.withSubsystem(this);
    // The follower must be created first so it can be attached to the leader's config.
    m_followerMotor =
        new TalonFXWrapper(
            m_flywheelFollowerMotor, FlywheelConstants.FOLLOWER_MOTOR, m_followerMotorConfig);
    m_leaderMotor =
        new TalonFXWrapper(
            m_flywheelLeaderMotor,
            FlywheelConstants.LEADER_MOTOR,
            m_leaderMotorConfig.withLooselyCoupledFollowers(m_followerMotor));
    m_flywheel = new FlyWheel(FlywheelConstants.FLY_WHEEL_CONFIG, m_leaderMotor);
    flywheelOffset = FlywheelConstants.DEFAULT_OFFSET_RPM;
  }

  /** Returns the single instance, creating it on first use. */
  public static FlywheelSubsystem getInstance() {
    if (m_instance == null) {
      m_instance = new FlywheelSubsystem();
    }
    return m_instance;
  }

  /**
   * Returns the current flywheel angular velocity as measured by the motor encoder.
   *
   * @return Current flywheel speed.
   */
  public AngularVelocity getVelocity() {
    return m_flywheel.getSpeed();
  }

  /**
   * Returns the current flywheel velocity setpoint, if one is active. If no setpoint is active,
   * returns zero.
   *
   * @return Current flywheel velocity setpoint.
   */
  private AngularVelocity getVelocitySetpoint() {
    return m_flywheel.getMechanismSetpointVelocity().orElse(RPM.of(0));
  }

  /**
   * Closed-loop speed control of the flywheel. The motor keeps holding the speed after the command
   * ends.
   *
   * @param speed target speed after gearing
   * @return command that ends once the speed is within tolerance
   */
  public Command setVelocity(AngularVelocity speed) {
    return m_flywheel.runTo(speed, FlywheelConstants.TOLERANCE);
  }

  /**
   * Drives the flywheel in open-loop at a fixed duty cycle.
   *
   * @param dutyCycle Output fraction in [-1, 1].
   * @return A command that applies the given duty cycle while scheduled.
   */
  public Command setDutyCycle(double dutyCycle) {
    /*
     * Since duty cycle is not automatically applied to the follower motor,
     * apply the same duty cycle to both motors in parallel.
     */
    return Commands.parallel(
            Commands.startRun(
                    m_leaderMotor::stopClosedLoopController,
                    () -> m_leaderMotor.setDutyCycle(dutyCycle))
                .finallyDo(m_leaderMotor::startClosedLoopController),
            Commands.startRun(
                    m_followerMotor::stopClosedLoopController,
                    () -> m_followerMotor.setDutyCycle(dutyCycle))
                .finallyDo(m_followerMotor::startClosedLoopController))
        .withName(this.getName() + " SetDutyCycle");
  }

  /**
   * Supplier-based velocity command, suitable for joystick-driven or dashboard-driven speed control
   * where the setpoint changes each loop iteration. Unlike {@link #setVelocity(AngularVelocity)},
   * this command never finishes, so it keeps polling the supplier every cycle for as long as it is
   * scheduled.
   *
   * @param speed Supplier of the desired angular velocity.
   * @return A command that continuously polls the supplier and updates the setpoint.
   */
  public Command setVelocity(Supplier<AngularVelocity> speed) {
    return m_flywheel.run(speed);
  }

  /**
   * Supplier-based duty-cycle command, mirroring {@link #setVelocity(Supplier)} for open-loop use
   * cases.
   *
   * @param dutyCycle Supplier of the output fraction in [-1, 1].
   * @return A command that continuously polls the supplier.
   */
  public Command setDutyCycle(Supplier<Double> dutyCycle) {
    /*
     * Since duty cycle is not automatically applied to the follower motor,
     * apply the same duty cycle to both motors in parallel.
     */
    return Commands.parallel(
            Commands.startRun(
                    m_leaderMotor::stopClosedLoopController,
                    () -> m_leaderMotor.setDutyCycle(dutyCycle.get()))
                .finallyDo(m_leaderMotor::startClosedLoopController),
            Commands.startRun(
                    m_followerMotor::stopClosedLoopController,
                    () -> m_followerMotor.setDutyCycle(dutyCycle.get()))
                .finallyDo(m_followerMotor::startClosedLoopController))
        .withName(this.getName() + " SetDutyCycle");
  }

  /**
   * Stops the flywheel by disabling closed-loop control and commanding zero duty cycle.
   *
   * @return A one-shot command that stops the mechanism.
   */
  public Command stop() {
    return this.runOnce(() -> m_leaderMotor.stopClosedLoopController()).andThen(setDutyCycle(0));
  }

  /**
   * Runs a SysId routine on the flywheel mechanism. This command will run a series of quasistatic
   * and dynamic tests, logging the results to the Phoenix SignalLogger. The routine will stop the
   * closed-loop controller before starting and restart it after finishing. The routine will also
   * log the state of the test to the SignalLogger.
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
                Volts.of(1).per(Second),
                // The step voltage output used for dynamic test routines. Defaults to 7 volts
                // if left null.
                Volts.of(12),
                // Safety timeout for the test routine commands. Defaults to 10 seconds if
                // left null.
                Seconds.of(12),
                // Log state with Phoenix SignalLogger class
                (state) -> SignalLogger.writeString("state", state.toString())),
            new SysIdRoutine.Mechanism(
                (volts) -> m_flywheelLeaderMotor.setControl(m_voltReq.withOutput(volts.in(Volts))),
                null,
                this));

    Command group =
        Commands.print("Starting SysId!")
            .beforeStarting(Commands.runOnce(m_leaderMotor::stopClosedLoopController))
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
            .finallyDo(m_leaderMotor::startClosedLoopController)
            .andThen(Commands.print(getName() + " SysId test done."));

    return group.beforeStarting(() -> SignalLogger.start()).finallyDo(() -> SignalLogger.stop());
  }

  /**
   * @return true if a speed setpoint is active and the flywheel is within tolerance of it
   */
  public boolean isAtSetpoint() {
    return isAtSetpoint(getVelocity());
  }

  /**
   * Same check as {@link FlyWheel#isNear(AngularVelocity, AngularVelocity)} (current speed within
   * tolerance of the setpoint), but evaluated against an already-read speed so callers that also
   * need the speed don't refresh the velocity signal twice, and without allocating a throwaway
   * Trigger.
   */
  private boolean isAtSetpoint(AngularVelocity currentVelocity) {
    return m_flywheel
        .getMechanismSetpointVelocity()
        .map(setpoint -> currentVelocity.isNear(setpoint, FlywheelConstants.TOLERANCE))
        .orElse(false);
  }

  /**
   * @return instant command that raises the speed trim by 50 RPM
   */
  public Command increaseFlywheelOffsetSpeed() {
    return Commands.runOnce(() -> plusFlywheelOffset(50));
  }

  /**
   * @return instant command that lowers the speed trim by 50 RPM
   */
  public Command decreaseFlywheelOffsetSpeed() {
    return Commands.runOnce(() -> plusFlywheelOffset(-50));
  }

  /**
   * @return instant command that restores the default speed trim
   */
  public Command resetFlywheelOffset() {
    return Commands.runOnce(() -> flywheelOffset = FlywheelConstants.DEFAULT_OFFSET_RPM);
  }

  /**
   * @param measure amount to add to the speed trim, in RPM
   */
  public void plusFlywheelOffset(double measure) {
    flywheelOffset = flywheelOffset.plus(RPM.of(measure));
  }

  /** Publishes this mechanism's state to the dashboard. */
  @Override
  public void periodic() {
    // Library telemetry is skipped on a real field to save loop time and bandwidth. Checked live
    // because the FMS is not yet attached when the mechanism configs are built.
    if (!DriverStation.isFMSAttached()) {
      m_flywheel.updateTelemetry();
    }

    // Read the velocity once and use it for both published values.
    AngularVelocity velocity = getVelocity();

    SmartDashboard.putNumber("ShooterFlywheelMech/setpoint (RPM)", getVelocitySetpoint().in(RPM));
    SmartDashboard.putNumber("ShooterFlywheelMech/velocity (RPM)", velocity.in(RPM));

    SmartDashboard.putBoolean("ShooterFlywheelMech/isAtSetpoint", isAtSetpoint(velocity));
    SmartDashboard.putNumber(
        // Note: baseUnitMagnitude() is in radians per second, despite the RPM label.
        "ShooterFlywheelMech/flywheelOffset (RPM)", flywheelOffset.baseUnitMagnitude());
  }

  /** Advances the physics simulation. */
  @Override
  public void simulationPeriodic() {
    m_flywheel.simIterate();
  }
}
