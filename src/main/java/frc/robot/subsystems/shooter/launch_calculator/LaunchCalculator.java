package frc.robot.subsystems.shooter.launch_calculator;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.RPM;
import static frc.robot.subsystems.shooter.launch_calculator.LaunchConstants.flywheelSpeedMap;
import static frc.robot.subsystems.shooter.launch_calculator.LaunchConstants.hoodAngleMap;
import static frc.robot.subsystems.shooter.launch_calculator.LaunchConstants.passingFlywheelSpeedMap;
import static frc.robot.subsystems.shooter.launch_calculator.LaunchConstants.passingHoodAngleMap;
import static frc.robot.subsystems.shooter.launch_calculator.LaunchConstants.passingTimeOfFlightMap;
import static frc.robot.subsystems.shooter.launch_calculator.LaunchConstants.phaseDelay;
import static frc.robot.subsystems.shooter.launch_calculator.LaunchConstants.robotToLauncher;
import static frc.robot.subsystems.shooter.launch_calculator.LaunchConstants.timeOfFlightMap;
import static frc.robot.subsystems.shooter.launch_calculator.LaunchUtil.getDriveAngleWithLauncherOffset;
import static frc.robot.subsystems.shooter.launch_calculator.LaunchUtil.getPassingTarget;
import static frc.robot.subsystems.shooter.launch_calculator.LaunchUtil.getTurretAngleToHub;
import static frc.robot.subsystems.shooter.launch_calculator.LaunchUtil.getTurretAngleToPassingTarget;
import static frc.robot.subsystems.shooter.launch_calculator.LaunchUtil.toTransform2d;
import static frc.robot.subsystems.shooter.launch_calculator.LaunchUtil.transformVelocity;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.FieldConstants;
import frc.robot.subsystems.shooter.flywheel.FlywheelSubsystem;
import frc.robot.subsystems.shooter.turret.TurretSubsystem;
import frc.robot.subsystems.swervedrive.SwerveDriveSubsystem;

/**
 * Works out how to aim: turret angle, hood angle and flywheel speed for the current robot position
 * and motion.
 *
 * <p>On the alliance wall side of its hub the robot targets the hub; past the hub it switches to
 * passing. The result is cached for one loop (see {@link #clearLaunchingParameters()}).
 */
public class LaunchCalculator {
  private static LaunchCalculator m_instance;

  private LaunchCalculator() {}

  // Written below but not currently read.
  private Angle lastHoodAngle;
  private Rotation2d lastDriveAngle;

  // Kept for publishing in simulation.
  private Pose2d lastLookaheadRobotPose = new Pose2d();

  // Constant launcher offsets, derived once instead of on every calculation.
  private static final Transform2d ROBOT_TO_LAUNCHER_2D = toTransform2d(robotToLauncher);
  private static final Translation2d ROBOT_TO_LAUNCHER_TRANSLATION_2D =
      robotToLauncher.getTranslation().toTranslation2d();

  private final StructPublisher<Pose2d> lookaheadRobotPosePublisher =
      NetworkTableInstance.getDefault()
          .getStructTopic("/LaunchCalculator/LookaheadRobotPose", Pose2d.struct)
          .publish();

  public static LaunchCalculator getInstance() {
    if (m_instance == null) {
      m_instance = new LaunchCalculator();
    }
    return m_instance;
  }

  /**
   * One aiming solution.
   *
   * @param turretAngle turret setpoint
   * @param hoodAngle hood setpoint
   * @param flywheelSpeed flywheel setpoint, including the driver trim
   * @param timeOfFlight estimated flight time in seconds
   * @param passing true if passing, false if shooting at the hub
   */
  public record LaunchingParameters(
      Angle turretAngle,
      Angle hoodAngle,
      AngularVelocity flywheelSpeed,
      double timeOfFlight,
      boolean passing) {}

  private LaunchingParameters latestParameters = null;

  // public static double getMinTimeOfFlight() {
  //   return timeOfFlightMap.get(minDist);
  // }

  // public static double getMaxTimeOfFlight() {
  //   return timeOfFlightMap.get(maxDist);
  // }

  /** Returns this loop's aiming solution, calculating it on the first call of the loop. */
  public LaunchingParameters getParameters() {
    if (latestParameters != null) {
      return latestParameters;
    }

    final SwerveDriveSubsystem swerve = SwerveDriveSubsystem.getInstance();

    // Step 1: read the robot state once, so every step below uses the same values.
    final Pose2d currentPose = swerve.getPose();
    final Rotation2d robotAngle = currentPose.getRotation();
    boolean alliance = swerve.isRedAlliance();
    // Pass when the robot is on the field side of its own hub.
    boolean passing =
        (alliance)
            ? (currentPose.getX() < FieldConstants.RED_HUB_CENTER.getX())
            : (currentPose.getX() > FieldConstants.BLUE_HUB_CENTER.getX());
    final Translation2d allianceHub =
        alliance ? FieldConstants.RED_HUB_CENTER : FieldConstants.BLUE_HUB_CENTER;
    ChassisSpeeds robotRelativeVelocity = swerve.getRobotVelocity();
    // Step 2: predict where the robot will be after the system's response delay.
    Pose2d estimatedPose =
        currentPose.exp(
            new Twist2d(
                robotRelativeVelocity.vxMetersPerSecond * phaseDelay,
                robotRelativeVelocity.vyMetersPerSecond * phaseDelay,
                robotRelativeVelocity.omegaRadiansPerSecond * phaseDelay));
    // Step 3: pick the target and find the launcher position relative to it.
    Translation2d target = passing ? getPassingTarget() : allianceHub;
    Pose2d launcherPosition = TurretSubsystem.getPose(estimatedPose);
    final Translation2d launcherTranslation = launcherPosition.getTranslation();
    double launcherToTargetDistance = launcherTranslation.getDistance(target);

    // Step 4: launcher velocity on the field. The measured velocity is robot-relative, so rotate it
    // by the heading. Outside autonomous, also add the effect of robot rotation on the launcher.
    var robotVelocity = ChassisSpeeds.fromRobotRelativeSpeeds(robotRelativeVelocity, robotAngle);
    ChassisSpeeds launcherVelocity =
        DriverStation.isAutonomous()
            ? robotVelocity
            : transformVelocity(robotVelocity, ROBOT_TO_LAUNCHER_TRANSLATION_2D, robotAngle);
    final InterpolatingDoubleTreeMap tofMap = passing ? passingTimeOfFlightMap : timeOfFlightMap;
    double timeOfFlight = 0.0;
    Translation2d lookaheadTranslation = launcherTranslation;
    double lookaheadLauncherToTargetDistance = launcherToTargetDistance;
    SmartDashboard.putNumber("launcherToTargetDistance", launcherToTargetDistance);

    // Step 5: lead the target. The fuel inherits the launcher's velocity, so shift the launch point
    // by velocity times flight time. Flight time depends on distance, so repeat until the estimate
    // settles.
    for (int i = 0; i < 10; i++) {
      timeOfFlight = tofMap.get(lookaheadLauncherToTargetDistance);
      double effectiveTOF = timeOfFlight;
      double offsetX =
          launcherVelocity.vxMetersPerSecond * effectiveTOF * LaunchConstants.lookaheadMultiplier;
      double offsetY =
          launcherVelocity.vyMetersPerSecond * effectiveTOF * LaunchConstants.lookaheadMultiplier;
      lookaheadTranslation = launcherTranslation.plus(new Translation2d(offsetX, offsetY));
      lookaheadLauncherToTargetDistance = lookaheadTranslation.getDistance(target);
    }
    Pose2d lookaheadPose = new Pose2d(lookaheadTranslation, launcherPosition.getRotation());

    // Step 6: turn the shifted launch point into turret, hood and flywheel setpoints.
    Pose2d lookaheadRobotPose = lookaheadPose.transformBy(ROBOT_TO_LAUNCHER_2D);
    lastLookaheadRobotPose = lookaheadRobotPose;
    Rotation2d driveAngle = getDriveAngleWithLauncherOffset(lookaheadRobotPose, target);

    Angle turretAngle =
        (passing
            ? getTurretAngleToPassingTarget(lookaheadRobotPose)
            : getTurretAngleToHub(lookaheadRobotPose));

    // Empirical correction: subtract up to fudgeFactor degrees, scaled by the cosine of the
    // robot-relative direction between target and turret.
    Angle cosineFudgeFactor =
        Degrees.of(
            Math.cos(
                    TurretSubsystem.getPose(currentPose)
                        .getTranslation()
                        .minus(target)
                        .getAngle()
                        .minus(robotAngle)
                        .getRadians())
                * LaunchConstants.fudgeFactor);

    turretAngle = turretAngle.minus(cosineFudgeFactor);

    Angle hoodAngle =
        (passing
            ? Degrees.of(passingHoodAngleMap.get(lookaheadLauncherToTargetDistance))
            : Degrees.of(hoodAngleMap.get(lookaheadLauncherToTargetDistance)));

    // Angle hoodAngle = Degrees.of(hoodAngleMap.get(lookaheadLauncherToTargetDistance.in(Meters)));

    if (lastDriveAngle == null) lastDriveAngle = driveAngle;
    if (lastHoodAngle == null || Double.isNaN(lastHoodAngle.in(Degrees))) lastHoodAngle = hoodAngle;

    AngularVelocity flywheelVelocity =
        (passing
                ? RPM.of(passingFlywheelSpeedMap.get(lookaheadLauncherToTargetDistance))
                : RPM.of(flywheelSpeedMap.get(lookaheadLauncherToTargetDistance)))
            .plus(FlywheelSubsystem.getInstance().flywheelOffset);

    // AngularVelocity flywheelVelocity =
    //     RPM.of(flywheelSpeedMap.get(lookaheadLauncherToTargetDistance.in(Meters)));

    latestParameters =
        new LaunchingParameters(turretAngle, hoodAngle, flywheelVelocity, timeOfFlight, passing);
    return latestParameters;
  }

  /** Discards the cached solution. Called once at the end of every loop. */
  public void clearLaunchingParameters() {
    latestParameters = null;
  }

  /** Publishes the lead-compensated pose, for visualization. */
  public void publishLookaheadRobotPose() {
    lookaheadRobotPosePublisher.set(lastLookaheadRobotPose);
  }
}
