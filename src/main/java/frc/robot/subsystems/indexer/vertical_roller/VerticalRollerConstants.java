package frc.robot.subsystems.indexer.vertical_roller;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.Seconds;

import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj.DriverStation;
import yams.gearing.GearBox;
import yams.gearing.MechanismGearing;
import yams.mechanisms.config.FlyWheelConfig;
import yams.motorcontrollers.SmartMotorControllerConfig;
import yams.motorcontrollers.SmartMotorControllerConfig.MotorMode;
import yams.telemetry.SmartMotorControllerTelemetryConfig;

/** Hardware IDs, limits and tuning for the vertical roller. */
public class VerticalRollerConstants {
  public static final DCMotor MOTOR = DCMotor.getNEO(1);
  public static final int CAN_ID = 34;

  public static final AngularVelocity TOLERANCE = RPM.of(10); // TODO

  private static final AngularVelocity MAX_SPEED = RPM.of(1619);
  public static final AngularVelocity FEEDING_SPEED = MAX_SPEED;
  public static final AngularVelocity STORING_SPEED = RPM.of(200); // TODO

  // Positive is outtake, negative is intake direction
  public static final double INTAKE_DUTY_CYCLE = -0.40;
  public static final double OUTTAKE_DUTY_CYCLE = 0.40;
  public static final double STORING_DUTY_CYCLE = 0.40;

  /**
   * Motor controller setup: control gains, gearing, current limits and telemetry. The "Sim" gains
   * are used only in simulation.
   */
  public static final SmartMotorControllerConfig SMC_CONFIG =
      new SmartMotorControllerConfig()
          .withClosedLoopController(0.00016541, 0, 0) // TODO
          .withSimClosedLoopController(0, 0, 0)
          .withGearing(new MechanismGearing(GearBox.fromReductionStages(2.18)))
          .withIdleMode(MotorMode.COAST)
          .withTelemetry(
              "VerticalRollerMotor",
              new SmartMotorControllerTelemetryConfig()
                  .withTelemetryVerbosity(SmartMotorControllerConfig.TelemetryVerbosity.LOW)
                  // .withDataLogName("VerticalRollerMotor") // TODO: Enable data logging once USB
                  // stick is connected
                  // This flag is read once at startup, before the FMS connects. Match-time
                  // telemetry is actually turned off in the subsystem's periodic().
                  .withNetworkTables(!DriverStation.isFMSAttached()))
          .withStatorCurrentLimit(Amps.of(20))
          .withMotorInverted(false)
          .withClosedLoopRampRate(Seconds.of(0.25))
          .withOpenLoopRampRate(Seconds.of(0.25))
          .withFeedforward(new SimpleMotorFeedforward(0.27937, 0.089836, 0.014557)) // TODO
          .withSimFeedforward(new SimpleMotorFeedforward(0.0102, 0.4382, 0));

  public static final FlyWheelConfig FLY_WHEEL_CONFIG =
      new FlyWheelConfig()
          .withDiameter(Inches.of(1.25))
          // .withTelemetry("VerticalRollerMech", TelemetryVerbosity.LOW)
          .withSpeedometerSimulation(MAX_SPEED);
}
