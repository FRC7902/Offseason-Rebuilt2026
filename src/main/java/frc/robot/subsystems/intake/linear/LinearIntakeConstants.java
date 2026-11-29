package frc.robot.subsystems.intake.linear;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.MetersPerSecondPerSecond;
import static edu.wpi.first.units.Units.Pounds;

import edu.wpi.first.math.controller.ElevatorFeedforward;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.wpilibj.DriverStation;
import yams.gearing.GearBox;
import yams.gearing.MechanismGearing;
import yams.mechanisms.config.ElevatorConfig;
import yams.mechanisms.config.MechanismPositionConfig;
import yams.motorcontrollers.SmartMotorControllerConfig;
import yams.motorcontrollers.SmartMotorControllerConfig.MotorMode;
import yams.telemetry.SmartMotorControllerTelemetryConfig;

/** Hardware IDs, limits and tuning for the linear (extending) intake. */
public class LinearIntakeConstants {

  public static final DCMotor MOTOR = DCMotor.getKrakenX60Foc(1);
  public static final int CAN_ID = 20;

  public static final int LEFT_EXTENDED_LIMIT_SWITCH_DIO = 3; // TODO
  public static final int LEFT_RETRACTED_LIMIT_SWITCH_DIO = 4; // TODO
  public static final int RIGHT_EXTENDED_LIMIT_SWITCH_DIO = 5; // TODO
  public static final int RIGHT_RETRACTED_LIMIT_SWITCH_DIO = 7; // TODO

  // Maximum error that still counts as having arrived.
  public static final Distance TOLERANCE = Meters.of(0.01);

  /**
   * Max time each shuffle step may run. A step that times out means the carriage was blocked (e.g.
   * hopper full), so the shuffle re-reads the height and picks the next stage.
   */
  public static final double SHUFFLE_STEP_TIMEOUT_SECONDS = 1.0; // TODO tune on robot

  // Carriage positions, measured outward from fully retracted.
  public static final Distance FULLY_RETRACTED = Meters.zero();
  public static final Distance FULLY_EXTENDED = Meters.of(0.266128);
  public static final Distance MIDPOINT_DISTANCE = Meters.of(0.220);
  public static final Distance NEAR_FULLY_RETRACTED = Meters.of(0.0742); // TODO
  public static final Distance SHUFFLE_MIDPOINT = Meters.of(0.2226437); // TODO

  // Shuffle patterns, visited in order. See IntakeSystem.getShuffleCommand() for how one is chosen.
  public static final Distance[] FIRST_SHUFFLE_DISTANCES = { // TODO
    SHUFFLE_MIDPOINT, FULLY_EXTENDED, MIDPOINT_DISTANCE, SHUFFLE_MIDPOINT, NEAR_FULLY_RETRACTED
  };

  public static final Distance[] SECOND_SHUFFLE_DISTANCES = { // TODO
    NEAR_FULLY_RETRACTED,
    MIDPOINT_DISTANCE,
    NEAR_FULLY_RETRACTED,
    MIDPOINT_DISTANCE,
    FULLY_RETRACTED
  };

  public static final Distance[] REPEATING_SHUFFLE_DISTANCES = { // TODO
    FULLY_RETRACTED, NEAR_FULLY_RETRACTED
  };

  /**
   * Motor controller setup: control gains, gearing, current limits and telemetry. The "Sim" gains
   * are used only in simulation.
   */
  public static final SmartMotorControllerConfig SMC_CONFIG =
      new SmartMotorControllerConfig()
          .withMechanismCircumference(Inches.of(1.5).times(Math.PI)) // 1.5 in pitch diameter
          .withClosedLoopController(100, 0, 0)
          .withSimClosedLoopController(25, 0, 0.3)
          .withTrapezoidalProfile(MetersPerSecond.of(1.5), MetersPerSecondPerSecond.of(1.5))
          .withSoftLimits(FULLY_RETRACTED, FULLY_EXTENDED)
          .withGearing(new MechanismGearing(GearBox.fromReductionStages(8.1)))
          .withIdleMode(MotorMode.COAST)
          .withTelemetry(
              "LinearIntakeMotor",
              new SmartMotorControllerTelemetryConfig()
                  .withTelemetryVerbosity(SmartMotorControllerConfig.TelemetryVerbosity.LOW)
                  // .withDataLogName("LinearIntakeMotor") // TODO: Enable data logging once USB
                  // stick is connected
                  // This flag is read once at startup, before the FMS connects. Match-time
                  // telemetry is actually turned off in the subsystem's periodic().
                  .withNetworkTables(!DriverStation.isFMSAttached()))
          .withStatorCurrentLimit(Amps.of(60)) // TODO
          .withSupplyCurrentLimit(Amps.of(20)) // TODO
          .withMotorInverted(false)
          .withFeedforward(new ElevatorFeedforward(0.28544, -0.047288, 0.64354, 0.028718))
          .withSimFeedforward(new ElevatorFeedforward(0, 0.1998, 0, 0))
          .withSimStartingPosition(FULLY_RETRACTED);

  // Mounting geometry, used by the simulation.
  private static final MechanismPositionConfig ROBOT_TO_MECHANISM =
      new MechanismPositionConfig()
          .withMaxRobotHeight(Meters.of(1.5))
          .withMaxRobotLength(Meters.of(0.75))
          .withRelativePosition(new Translation3d(Meters.of(-0.25), Meters.of(0), Meters.of(0.5)));

  public static final Angle MECHANISM_ANGLE = Degrees.of(15.626606);

  public static final ElevatorConfig ELEVATOR_CONFIG =
      new ElevatorConfig()
          .withHardLimits(FULLY_RETRACTED, FULLY_EXTENDED)
          // .withTelemetry("LinearIntakeMech", TelemetryVerbosity.LOW)
          .withMechanismPositionConfig(ROBOT_TO_MECHANISM)
          .withAngle(MECHANISM_ANGLE)
          .withCarriageWeight(Pounds.of(7.933));
}
