package frc.robot.subsystems.indexer.feeder;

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

/** The feeder that pushes fuel from the indexer into the shooter. */
public class FeederSubsystem extends SubsystemBase {
  private static FeederSubsystem m_instance;

  private final TalonFX m_feederMotor;
  private final SmartMotorControllerConfig m_motorConfig;
  private final SmartMotorController m_motor;
  private final FlyWheel m_feeder;

  private FeederSubsystem() {
    m_feederMotor = new TalonFX(FeederConstants.CAN_ID);
    m_motorConfig = FeederConstants.SMC_CONFIG.withSubsystem(this);
    m_motor = new TalonFXWrapper(m_feederMotor, FeederConstants.MOTOR, m_motorConfig);
    m_feeder = new FlyWheel(FeederConstants.FLY_WHEEL_CONFIG, m_motor);
  }

  /** Returns the single instance, creating it on first use. */
  public static FeederSubsystem getInstance() {
    if (m_instance == null) {
      m_instance = new FeederSubsystem();
    }
    return m_instance;
  }

  /**
   * Returns the current feeder angular velocity as measured by the motor encoder.
   *
   * @return Current feeder speed.
   */
  public AngularVelocity getVelocity() {
    return m_feeder.getSpeed();
  }

  /**
   * Returns the current feeder velocity setpoint, if one is active. If no setpoint is active,
   * returns zero.
   *
   * @return Current feeder velocity setpoint.
   */
  private AngularVelocity getVelocitySetpoint() {
    return m_feeder.getMechanismSetpointVelocity().orElse(RPM.of(0));
  }

  /**
   * Closed-loop speed control of the feeder. The motor keeps holding the speed after the command
   * ends.
   *
   * @param speed target speed after gearing
   * @return command that ends once the speed is within tolerance
   */
  public Command setVelocity(AngularVelocity speed) {
    return m_feeder.runTo(speed, FeederConstants.TOLERANCE);
  }

  /**
   * Drives the feeder in open-loop at a fixed duty cycle.
   *
   * @param dutyCycle Output fraction in [-1, 1].
   * @return A command that applies the given duty cycle while scheduled.
   */
  public Command setDutyCycle(double dutyCycle) {
    return m_feeder.set(dutyCycle);
  }

  /**
   * Like {@link #setVelocity(AngularVelocity)}, but takes the target from a supplier. The setpoint
   * is read once when the command starts; it is not tracked continuously.
   *
   * @param speed source of the target speed
   * @return command that ends once the speed is within tolerance
   */
  public Command setVelocity(Supplier<AngularVelocity> speed) {
    return m_feeder.runTo(speed, FeederConstants.TOLERANCE);
  }

  /**
   * Supplier-based duty-cycle command, mirroring {@link #setVelocity(Supplier)} for open-loop use
   * cases.
   *
   * @param dutyCycle Supplier of the output fraction in [-1, 1].
   * @return A command that continuously polls the supplier.
   */
  public Command setDutyCycle(Supplier<Double> dutyCycle) {
    return m_feeder.set(dutyCycle);
  }

  /**
   * Stops the feeder by disabling closed-loop control and commanding zero duty cycle.
   *
   * @return A one-shot command that stops the mechanism.
   */
  public Command stop() {
    return this.runOnce(() -> m_motor.stopClosedLoopController()).andThen(setDutyCycle(0));
  }

  /**
   * Runs a SysId routine on the feeder mechanism. This command will run a series of quasistatic and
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
                (volts) -> m_feederMotor.setControl(m_voltReq.withOutput(volts.in(Volts))),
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

  /** Publishes this mechanism's state to the dashboard. */
  @Override
  public void periodic() {
    // Library telemetry is skipped on a real field to save loop time and bandwidth. Checked live
    // because the FMS is not yet attached when the mechanism configs are built.
    if (!DriverStation.isFMSAttached()) {
      m_feeder.updateTelemetry();
    }

    SmartDashboard.putNumber("FeederMech/setpoint (RPM)", getVelocitySetpoint().in(RPM));
    SmartDashboard.putNumber("FeederMech/velocity (RPM)", getVelocity().in(RPM));
  }

  /** Advances the physics simulation. */
  @Override
  public void simulationPeriodic() {
    m_feeder.simIterate();
  }
}
