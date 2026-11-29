package frc.robot.subsystems.shooter.launch_calculator;

import static edu.wpi.first.units.Units.Degrees;
import static frc.robot.subsystems.shooter.launch_calculator.LaunchConstants.*;
import static frc.robot.subsystems.shooter.turret.TurretConstants.*;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.*;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.FieldConstants;
import frc.robot.subsystems.shooter.turret.TurretSubsystem;
import frc.robot.subsystems.swervedrive.SwerveDriveSubsystem;

/** Geometry helpers for the launch calculator. */
public class LaunchUtil {
  // Last choice of passing target half, used for the hysteresis at the field center line.
  private static boolean lastPassingUpper = true;

  // Helpers
  /**
   * @return this alliance's passing target on the same half of the field as the robot
   */
  public static Translation2d getPassingTarget() {
    double robotY = SwerveDriveSubsystem.getInstance().getPose().getTranslation().getY();
    Alliance alliance =
        DriverStation.getAlliance().orElse(Alliance.Blue); // this makes it not crash during sim
    // Near the center line keep the previous target, so driving along the middle of the field
    // doesn't swing the turret back and forth between the two passing targets.
    double fromCenter = robotY - FieldConstants.FIELD_WIDTH / 2;
    if (fromCenter > PASSING_SWITCH_HYSTERESIS_METERS) {
      lastPassingUpper = true;
    } else if (fromCenter < -PASSING_SWITCH_HYSTERESIS_METERS) {
      lastPassingUpper = false;
    }
    if (lastPassingUpper) {
      return (alliance == Alliance.Red)
          ? FieldConstants.PASSING_UP_RED
          : FieldConstants.PASSING_UP_BLUE;
    } else {
      return (alliance == Alliance.Red)
          ? FieldConstants.PASSING_DOWN_RED
          : FieldConstants.PASSING_DOWN_BLUE;
    }
  }

  /**
   * @param robotPose pose to aim from (robot center, not the turret)
   * @return turret angle that points at the hub, including the driver trim. Not yet wrapped into
   *     the turret's travel; the caller does that with {@link #wrapAngle}.
   */
  public static Angle getTurretAngleToHub(Pose2d robotPose) {
    Angle angleToAllianceHub = getAngleToAllianceHub(robotPose);
    // Turret's zero setpoint faces the back of the robot, i.e. the robot's heading + 180 deg.
    Angle turretZeroFieldAngle = robotPose.getRotation().getMeasure().plus(Degrees.of(180));
    Angle robotRotationCompensatedAngle =
        angleToAllianceHub
            .minus(turretZeroFieldAngle)
            .plus(TurretSubsystem.getInstance().turretOffset);

    SmartDashboard.putNumber(
        "LaunchCalculator/angleToAllianceHub (deg)", angleToAllianceHub.in(Degrees));
    SmartDashboard.putNumber(
        "LaunchCalculator/turretZeroFieldAngle (deg)", turretZeroFieldAngle.in(Degrees));
    SmartDashboard.putNumber(
        "LaunchCalculator/robotRotationCompensatedAngle (deg)",
        robotRotationCompensatedAngle.in(Degrees));

    return robotRotationCompensatedAngle;
  }

  /**
   * @param robotPose pose to aim from (robot center, not the turret)
   * @return turret angle that points at the passing target, including the driver trim. Not yet
   *     wrapped into the turret's travel; the caller does that with {@link #wrapAngle}.
   */
  public static Angle getTurretAngleToPassingTarget(Pose2d robotPose) {
    Angle angleToPassingTarget = getAngleToPassingTarget(robotPose);
    // Turret's zero setpoint faces the back of the robot, i.e. the robot's heading + 180 deg.
    Angle turretZeroFieldAngle = robotPose.getRotation().getMeasure().plus(Degrees.of(180));
    return angleToPassingTarget
        .minus(turretZeroFieldAngle)
        .plus(TurretSubsystem.getInstance().turretOffset);
  }

  /** Field-relative direction from the turret to the passing target. */
  private static Angle getAngleToPassingTarget(Pose2d robotPose) {
    Pose2d turretPose = TurretSubsystem.getPose(robotPose);
    Translation2d passingTarget = getPassingTarget();
    Translation2d hubDelta = passingTarget.minus(turretPose.getTranslation());
    return hubDelta.getAngle().getMeasure();
  }

  /** Field-relative direction from the turret to the hub. */
  private static Angle getAngleToAllianceHub(Pose2d robotPose) {
    Pose2d turretPose = TurretSubsystem.getPose(robotPose);
    Translation2d allianceHub = getAllianceHubTranslation2d();
    Translation2d hubDelta = allianceHub.minus(turretPose.getTranslation());
    return hubDelta.getAngle().getMeasure();
  }

  /** This alliance's hub position; blue if the alliance is unknown. */
  private static Translation2d getAllianceHubTranslation2d() {
    // Single DriverStation read (previously queried twice); no alliance -> blue hub, as before.
    DriverStation.Alliance alliance = DriverStation.getAlliance().orElse(null);
    if (alliance == DriverStation.Alliance.Red) {
      return FieldConstants.RED_HUB_CENTER;
    }
    return FieldConstants.BLUE_HUB_CENTER;
  }

  /** Absolute value of an angle. */
  private static Angle abs(Angle angle) {
    double deg = angle.in(Degrees);
    return deg < 0 ? Degrees.of(-deg) : angle;
  }

  /**
   * Converts a target angle into one the turret can reach. Because the travel exceeds one rotation,
   * some directions have two valid angles; the one closest to the current angle is chosen to avoid
   * an unnecessary full turn.
   *
   * <p>At the ends of travel the turret has to spin a full turn to keep following the target. If
   * the turret is already parked at a travel limit and the target is only a few degrees past it,
   * the turret holds at the limit instead. Without this, a target wobbling around the limit (sensor
   * noise, small robot rotations) made the turret start a full spin and come straight back.
   *
   * @param target desired turret angle, any multiple of 360 deg
   * @param currentAngle measured turret angle
   * @param lastSetpoint the turret's active setpoint, used for the hysteresis at the limits
   */
  static Angle wrapAngle(Angle target, Angle currentAngle, Angle lastSetpoint) {
    double lastDeg = lastSetpoint.in(Degrees);
    // The equivalent of the target closest to the last setpoint, ignoring the travel limits.
    double nearestDeg = lastDeg + MathUtil.inputModulus(target.in(Degrees) - lastDeg, -180, 180);
    double maxDeg = MAX_ANGLE.in(Degrees);
    double minDeg = MIN_ANGLE.in(Degrees);
    double holdDeg = WRAP_HYSTERESIS.in(Degrees);
    if (nearestDeg > maxDeg && nearestDeg - maxDeg <= holdDeg && lastDeg >= maxDeg - holdDeg) {
      return MAX_ANGLE;
    }
    if (nearestDeg < minDeg && minDeg - nearestDeg <= holdDeg && lastDeg <= minDeg + holdDeg) {
      return MIN_ANGLE;
    }

    // normalize target angle between min angle and max angle
    Angle normalized = target;
    while (normalized.gte(MAX_ANGLE)) {
      normalized = normalized.minus(FULL_ROTATION);
    }
    while (normalized.lt(MIN_ANGLE)) {
      normalized = normalized.plus(FULL_ROTATION);
    }

    Angle best = normalized;
    Angle bestDist = abs(normalized.minus(currentAngle));

    // check if lower end representation of target is closer
    Angle plusAlt = normalized.plus(FULL_ROTATION);
    if (plusAlt.lte(MAX_ANGLE)) {
      Angle d = abs(plusAlt.minus(currentAngle));
      if (d.lt(bestDist)) {
        best = plusAlt;
        bestDist = d;
      }
    }
    // check if higher end representation of target is closer
    Angle minusAlt = normalized.minus(FULL_ROTATION);
    if (minusAlt.gte(MIN_ANGLE)) {
      Angle d = abs(minusAlt.minus(currentAngle));
      if (d.lt(bestDist)) {
        best = minusAlt;
      }
    }

    return best;
  }

  /**
   * Velocity of a point mounted away from the robot center: the chassis velocity plus the
   * contribution of rotation at that offset.
   *
   * @param velocity field-relative chassis speeds
   * @param transform offset of the point from the robot center, in the robot frame
   * @param currentRotation robot heading
   */
  public static ChassisSpeeds transformVelocity(
      ChassisSpeeds velocity, Translation2d transform, Rotation2d currentRotation) {
    return new ChassisSpeeds(
        velocity.vxMetersPerSecond
            - velocity.omegaRadiansPerSecond
                * (transform.getX() * currentRotation.getSin()
                    + transform.getY() * currentRotation.getCos()),
        velocity.vyMetersPerSecond
            + velocity.omegaRadiansPerSecond
                * (transform.getX() * currentRotation.getCos()
                    - transform.getY() * currentRotation.getSin()),
        velocity.omegaRadiansPerSecond);
  }

  /** Flattens a 3D transform to 2D, keeping only x, y and yaw. */
  public static Transform2d toTransform2d(Transform3d transform3d) {
    Translation3d t = transform3d.getTranslation();
    Rotation3d r = transform3d.getRotation();

    Translation2d translation2d = new Translation2d(t.getX(), t.getY());
    Rotation2d rotation2d = new Rotation2d(r.getZ()); // yaw only

    return new Transform2d(translation2d, rotation2d);
  }

  /**
   * Robot heading that would point an off-center launcher at the target. The calculator computes
   * this but does not currently use the result.
   */
  public static Rotation2d getDriveAngleWithLauncherOffset(Pose2d robotPose, Translation2d target) {
    Rotation2d fieldToHubAngle = target.minus(robotPose.getTranslation()).getAngle();
    Rotation2d hubAngle =
        new Rotation2d(
            Math.asin(
                MathUtil.clamp(
                    robotToLauncher.getTranslation().getY()
                        / target.getDistance(robotPose.getTranslation()),
                    -1.0,
                    1.0)));
    return fieldToHubAngle.plus(hubAngle).plus(robotToLauncher.getRotation().toRotation2d());
  }
}
