package frc.robot.subsystems.indexer.feeder;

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

/** Hardware IDs, limits and tuning for the feeder, which pushes fuel into the shooter. */
public class FeederConstants {

  public static final DCMotor MOTOR = DCMotor.getKrakenX60Foc(1);
  public static final int CAN_ID = 4;

  public static final AngularVelocity TOLERANCE = RPM.of(30); // TODO

  private static final AngularVelocity MAX_SPEED = RPM.of(3718);
  public static final AngularVelocity FEEDER_SPEED = MAX_SPEED;

  public static final double FEEDING_DUTY_CYCLE = 1.0;

  /**
   * Motor controller setup: control gains, gearing, current limits and telemetry. The "Sim" gains
   * are used only in simulation.
   */
  public static final SmartMotorControllerConfig SMC_CONFIG =
      new SmartMotorControllerConfig()
          .withClosedLoopController(0.00016541, 0, 0) // TODO
          .withSimClosedLoopController(2, 0, 0.1)
          .withGearing(new MechanismGearing(GearBox.fromReductionStages(1.5556)))
          .withIdleMode(MotorMode.BRAKE)
          .withTelemetry(
              "FeederMotor",
              new SmartMotorControllerTelemetryConfig()
                  .withTelemetryVerbosity(SmartMotorControllerConfig.TelemetryVerbosity.LOW)
                  // .withDataLogName("FeederMotor") // TODO: Enable data logging once USB stick is
                  // connected
                  // This flag is read once at startup, before the FMS connects. Match-time
                  // telemetry is actually turned off in the subsystem's periodic().
                  .withNetworkTables(!DriverStation.isFMSAttached()))
          .withStatorCurrentLimit(Amps.of(40)) // TODO
          .withSupplyCurrentLimit(Amps.of(40)) // TODO
          .withMotorInverted(false)
          .withClosedLoopRampRate(Seconds.of(0.25))
          .withOpenLoopRampRate(Seconds.of(0.25))
          .withFeedforward(new SimpleMotorFeedforward(0.27937, 0.089836, 0.014557)) // TODO
          .withSimFeedforward(new SimpleMotorFeedforward(0.01, 0.192, 1));

  public static final FlyWheelConfig FLY_WHEEL_CONFIG =
      new FlyWheelConfig()
          .withDiameter(Inches.of(1.999302))
          // .withTelemetry("FeederMech", TelemetryVerbosity.LOW)
          .withSpeedometerSimulation(MAX_SPEED);
}
