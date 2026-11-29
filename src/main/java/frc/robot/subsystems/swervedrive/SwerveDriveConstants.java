package frc.robot.subsystems.swervedrive;

import static edu.wpi.first.units.Units.Degrees;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Angle;

/** Drivetrain tuning values. Hardware configuration lives in deploy/swerve/*.json. */
public final class SwerveDriveConstants {
  // Top chassis speed in m/s.
  public static final double MAX_SPEED = Units.feetToMeters(18); // TODO: tune max value

  // Translation speed as a fraction of the maximum.
  public static final double NORMAL_SPEED_MULTIPLIER = 0.55;
  public static final double FAST_SPEED_MULTIPLIER = 1.0;

  // Stick shaping, and speed fractions used while shooting at the hub or passing.
  public static final double DRIVER_TRANSLATION_STICK_CURVE_EXPONENT = 2.0;
  public static final double SLOW_MODE_TRANSLATION_SCALE = 0.10;
  public static final double SLOW_MODE_ROTATION_SCALE = 0.15;
  public static final double PASSING_SLOW_MODE_TRANSLATION_SCALE = 0.20;
  public static final double PASSING_SLOW_MODE_ROTATION_SCALE = 0.20;

  // Auto-aim tuning (currently unused).
  public static final double AUTO_AIM_VELOCITY_COMPENSATION_FACTOR = 1.2; // TODO
  public static final Angle AUTO_AIM_ANGLE_TARGET_ERROR = Degrees.of(2.5);
  public static final Angle AUTO_AIM_SHOOTER_READY_FEEDING_ANGLE_TARGET_ERROR = Degrees.of(5);
  public static final Angle AUTO_AIM_SHOOTER_READY_ANGLE_TARGET_ERROR = Degrees.of(10);
  public static final double AUTO_AIM_SCALE_TRANSLATION = 0.15; // TODO

  // Extra distance past the starting line (towards the neutral zone) that would
  // still be considered "in the alliance zone" for the purposes of auto-aiming.
  public static final double ALLIANCE_ZONE_TOLERANCE_TO_STARTING_LINE = 0.1281386;

  // Feeding targets (currently unused; passing uses the targets in FieldConstants).
  public static final Translation2d BLUE_LEFT_FEEDING_TARGET =
      new Translation2d(0.567625 + 0.5, 6.05175);
  public static final Translation2d BLUE_RIGHT_FEEDING_TARGET =
      new Translation2d(0.567625 + 0.5, 2.01725);
  public static final Translation2d RED_LEFT_FEEDING_TARGET =
      new Translation2d(15.973375 - 0.5, 2.01725);
  public static final Translation2d RED_RIGHT_FEEDING_TARGET =
      new Translation2d(15.973375 - 0.5, 6.05175);

  // Vision trust: x / y standard deviation is this times the tag distance squared. Larger values
  // make odometry rely less on the camera.
  public static final double BASE_STD_DEV = 0.5;

  // Vision filter limits (see SwerveDriveSubsystem.addLimelightMeasurement).
  // TODO: tune on the robot. These are starting guesses; watch Vision/<camera>/accepted.
  // Ignore camera frames while the robot turns faster than this (about 230 deg/s).
  public static final double VISION_MAX_ANGULAR_VELOCITY_RAD_PER_SEC = 4.0;
  // Single-tag frames need ambiguity below this (multi-tag frames still use 0.6).
  public static final double VISION_SINGLE_TAG_MAX_AMBIGUITY = 0.3;
  // Single-tag frames whose heading differs from the gyro by more than this are rejected.
  public static final double VISION_SINGLE_TAG_MAX_HEADING_ERROR_DEG = 15.0;
  // How far outside the field a vision pose may be before it is rejected.
  public static final double VISION_FIELD_MARGIN_METERS = 0.5;
}
