package frc.robot.subsystems.indexer.vertical_roller;

import static edu.wpi.first.units.Units.RPM;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import java.util.function.Supplier;
import yams.mechanisms.velocity.FlyWheel;
import yams.motorcontrollers.SmartMotorController;
import yams.motorcontrollers.SmartMotorControllerConfig;
import yams.motorcontrollers.local.SparkWrapper;

/** The vertical roller in the indexer, driven by a NEO on a SPARK MAX. */
public class VerticalRollerSubsystem extends SubsystemBase {
  private static VerticalRollerSubsystem m_instance;

  private final SparkMax m_verticalRollerMotor;
  private final SmartMotorControllerConfig m_motorConfig;
  private final SmartMotorController m_motor;
  private final FlyWheel m_verticalRoller;

  private VerticalRollerSubsystem() {
    m_verticalRollerMotor = new SparkMax(VerticalRollerConstants.CAN_ID, MotorType.kBrushless);
    m_motorConfig = VerticalRollerConstants.SMC_CONFIG.withSubsystem(this);
    m_motor = new SparkWrapper(m_verticalRollerMotor, VerticalRollerConstants.MOTOR, m_motorConfig);
    m_verticalRoller = new FlyWheel(VerticalRollerConstants.FLY_WHEEL_CONFIG, m_motor);
  }

  /** Returns the single instance, creating it on first use. */
  public static VerticalRollerSubsystem getInstance() {
    if (m_instance == null) {
      m_instance = new VerticalRollerSubsystem();
    }
    return m_instance;
  }

  /** Returns the current vertical roller angular velocity as measured by the motor encoder. */
  public AngularVelocity getVelocity() {
    return m_verticalRoller.getSpeed();
  }

  /**
   * Returns the current vertical roller velocity setpoint, if one is active. If no setpoint is
   * active, returns zero.
   *
   * @return Current vertical roller velocity setpoint.
   */
  private AngularVelocity getVelocitySetpoint() {
    return m_verticalRoller.getMechanismSetpointVelocity().orElse(RPM.of(0));
  }

  /**
   * Closed-loop speed control of the vertical roller. The motor keeps holding the speed after the
   * command ends.
   *
   * @param speed target speed after gearing
   * @return command that ends once the speed is within tolerance
   */
  public Command setVelocity(AngularVelocity speed) {
    return m_verticalRoller.runTo(speed, VerticalRollerConstants.TOLERANCE);
  }

  /**
   * Drives the vertical roller in open-loop at a fixed duty cycle.
   *
   * @param dutyCycle Output fraction in [-1, 1].
   * @return A command that applies the given duty cycle while scheduled.
   */
  public Command setDutyCycle(double dutyCycle) {
    return m_verticalRoller.set(dutyCycle);
  }

  /**
   * Like {@link #setVelocity(AngularVelocity)}, but takes the target from a supplier. The setpoint
   * is read once when the command starts; it is not tracked continuously.
   *
   * @param speed source of the target speed
   * @return command that ends once the speed is within tolerance
   */
  public Command setVelocity(Supplier<AngularVelocity> speed) {
    return m_verticalRoller.runTo(speed, VerticalRollerConstants.TOLERANCE);
  }

  /**
   * Supplier-based duty-cycle command, mirroring {@link #setVelocity(Supplier)} for open-loop use
   * cases.
   *
   * @param dutyCycle Supplier of the output fraction in [-1, 1].
   * @return A command that continuously polls the supplier.
   */
  public Command setDutyCycle(Supplier<Double> dutyCycle) {
    return m_verticalRoller.set(dutyCycle);
  }

  /**
   * Stops the vertical roller by disabling closed-loop control and commanding zero duty cycle.
   *
   * @return A one-shot command that stops the mechanism.
   */
  public Command stop() {
    return this.runOnce(() -> m_motor.stopClosedLoopController()).andThen(setDutyCycle(0));
  }

  /** Publishes this mechanism's state to the dashboard. */
  @Override
  public void periodic() {
    // Library telemetry is skipped on a real field to save loop time and bandwidth. Checked live
    // because the FMS is not yet attached when the mechanism configs are built.
    if (!DriverStation.isFMSAttached()) {
      m_verticalRoller.updateTelemetry();
    }

    SmartDashboard.putNumber("VerticalRollerMech/setpoint (RPM)", getVelocitySetpoint().in(RPM));
    SmartDashboard.putNumber("VerticalRollerMech/velocity (RPM)", getVelocity().in(RPM));
  }

  /** Advances the physics simulation. */
  @Override
  public void simulationPeriodic() {
    m_verticalRoller.simIterate();
  }
}
