package frc.robot.subsystems.intake.roller;

import static edu.wpi.first.units.Units.Amps;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

/** The roller that pulls fuel into the robot. Runs open-loop on a single TalonFX. */
public class IntakeRollerSubsystem extends SubsystemBase {
  private static IntakeRollerSubsystem m_instance;

  /** Intake roller motor controller. */
  private final TalonFX m_rollerMotor;

  private final CurrentLimitsConfigs m_currentLimits = new CurrentLimitsConfigs();

  /** Constructs the intake subsystem and initializes the motor controller. */
  private IntakeRollerSubsystem() {
    m_rollerMotor = new TalonFX(IntakeRollerConstants.CAN_ID);

    TalonFXConfiguration toConfigure = new TalonFXConfiguration();
    m_currentLimits
        .withSupplyCurrentLowerLimit(Amps.of(40)) // level the limit drops to if the draw stays high
        .withSupplyCurrentLimit(Amps.of(40)) // supply current limit
        .withSupplyCurrentLimitEnable(true); // enable the supply limit

    m_currentLimits
        .withStatorCurrentLimit(Amps.of(40)) // stator current limit
        .withStatorCurrentLimitEnable(true); // enable the stator limit

    toConfigure.CurrentLimits = m_currentLimits;

    m_rollerMotor.getConfigurator().apply(toConfigure);
  }

  public static IntakeRollerSubsystem getInstance() {
    if (m_instance == null) {
      m_instance = new IntakeRollerSubsystem();
    }
    return m_instance;
  }

  /**
   * Sets the roller output. The motor keeps running after the command ends.
   *
   * @param speed motor output from -1.0 to 1.0
   * @return instant command that applies the output
   */
  public Command setSpeed(double speed) {
    return this.runOnce(() -> m_rollerMotor.set(speed));
  }

  /**
   * @return instant command that stops the roller
   */
  public Command stop() {
    return this.runOnce(() -> m_rollerMotor.stopMotor());
  }

  @Override
  public void periodic() {
    SmartDashboard.putNumber("IntakeRollerMech/Duty Cycle", m_rollerMotor.get());
  }
}
