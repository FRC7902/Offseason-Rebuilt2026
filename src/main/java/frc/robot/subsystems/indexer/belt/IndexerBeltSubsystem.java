package frc.robot.subsystems.indexer.belt;

import static edu.wpi.first.units.Units.RPM;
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

/** The belt that moves fuel through the indexer. Two motors driven together. */
public class IndexerBeltSubsystem extends SubsystemBase {
  private static IndexerBeltSubsystem m_instance;

  private final TalonFX m_indexerBeltLeaderMotor;
  private final TalonFX m_indexerBeltFollowerMotor;
  private final SmartMotorControllerConfig m_leaderMotorConfig;
  private final SmartMotorControllerConfig m_followerMotorConfig;
  private final SmartMotorController m_leaderMotor;
  private final SmartMotorController m_followerMotor;
  private final FlyWheel m_indexerBelt;

  private IndexerBeltSubsystem() {
    m_indexerBeltLeaderMotor = new TalonFX(IndexerBeltConstants.LEADER_CAN_ID);
    m_indexerBeltFollowerMotor = new TalonFX(IndexerBeltConstants.FOLLOWER_CAN_ID);
    m_leaderMotorConfig = IndexerBeltConstants.LEADER_SMC_CONFIG.withSubsystem(this);
    m_followerMotorConfig = IndexerBeltConstants.FOLLOWER_SMC_CONFIG.withSubsystem(this);
    m_followerMotor =
        new TalonFXWrapper(
            m_indexerBeltFollowerMotor, IndexerBeltConstants.FOLLOWER_MOTOR, m_followerMotorConfig);
    m_leaderMotor =
        new TalonFXWrapper(
            m_indexerBeltLeaderMotor,
            IndexerBeltConstants.LEADER_MOTOR,
            m_leaderMotorConfig.withLooselyCoupledFollowers(m_followerMotor));
    m_indexerBelt = new FlyWheel(IndexerBeltConstants.FLY_WHEEL_CONFIG, m_leaderMotor);
  }

  /** Returns the single instance, creating it on first use. */
  public static IndexerBeltSubsystem getInstance() {
    if (m_instance == null) {
      m_instance = new IndexerBeltSubsystem();
    }
    return m_instance;
  }

  /**
   * Returns the current indexer belt angular velocity as measured by the motor encoder.
   *
   * @return Current indexer belt speed.
   */
  public AngularVelocity getVelocity() {
    return m_indexerBelt.getSpeed();
  }

  /**
   * Returns the current indexer belt velocity setpoint, if one is active. If no setpoint is active,
   * returns zero.
   *
   * @return Current indexer belt velocity setpoint.
   */
  private AngularVelocity getVelocitySetpoint() {
    return m_indexerBelt.getMechanismSetpointVelocity().orElse(RPM.of(0));
  }

  /**
   * Closed-loop speed control of the indexer belt. The motor keeps holding the speed after the
   * command ends.
   *
   * @param speed target speed after gearing
   * @return command that ends once the speed is within tolerance
   */
  public Command setVelocity(AngularVelocity speed) {
    return m_indexerBelt.runTo(speed, IndexerBeltConstants.TOLERANCE);
  }

  /**
   * Drives the indexer belt in open-loop at a fixed duty cycle.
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
   * Like {@link #setVelocity(AngularVelocity)}, but takes the target from a supplier. The setpoint
   * is read once when the command starts; it is not tracked continuously.
   *
   * @param speed source of the target speed
   * @return command that ends once the speed is within tolerance
   */
  public Command setVelocity(Supplier<AngularVelocity> speed) {
    return m_indexerBelt.runTo(speed, IndexerBeltConstants.TOLERANCE);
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
   * Stops the indexer belt by disabling closed-loop control and commanding zero duty cycle.
   *
   * @return A one-shot command that stops the mechanism.
   */
  public Command stop() {
    return this.runOnce(() -> m_leaderMotor.stopClosedLoopController()).andThen(setDutyCycle(0));
  }

  /**
   * Runs a SysId routine on the indexer belt mechanism. This command will run a series of
   * quasistatic and dynamic tests, logging the results to the Phoenix SignalLogger. The routine
   * will stop the closed-loop controller before starting and restart it after finishing. The
   * routine will also log the state of the test to the SignalLogger.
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
                null,
                // The step voltage output used for dynamic test routines. Defaults to 7 volts
                // if left null.
                null,
                // Safety timeout for the test routine commands. Defaults to 10 seconds if
                // left null.
                null,
                // Log state with Phoenix SignalLogger class
                (state) -> SignalLogger.writeString("state", state.toString())),
            new SysIdRoutine.Mechanism(
                (volts) ->
                    m_indexerBeltLeaderMotor.setControl(m_voltReq.withOutput(volts.in(Volts))),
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

  /** Publishes this mechanism's state to the dashboard. */
  @Override
  public void periodic() {
    // Library telemetry is skipped on a real field to save loop time and bandwidth. Checked live
    // because the FMS is not yet attached when the mechanism configs are built.
    if (!DriverStation.isFMSAttached()) {
      m_indexerBelt.updateTelemetry();
    }

    SmartDashboard.putNumber("IndexerBeltMech/setpoint (RPM)", getVelocitySetpoint().in(RPM));
    SmartDashboard.putNumber("IndexerBeltMech/velocity (RPM)", getVelocity().in(RPM));
  }

  /** Advances the physics simulation. */
  @Override
  public void simulationPeriodic() {
    m_indexerBelt.simIterate();
  }
}
