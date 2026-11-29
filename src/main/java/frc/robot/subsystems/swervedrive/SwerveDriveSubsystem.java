package frc.robot.subsystems.swervedrive;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Meter;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.commands.PathfindingCommand;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.trajectory.Trajectory;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Config;
import frc.robot.FieldConstants;
import frc.robot.utils.LimelightHelpers;
import frc.robot.utils.LimelightHelpers.PoseEstimate;
import java.io.File;
import java.util.HashMap;
import java.util.Map;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import swervelib.SwerveController;
import swervelib.SwerveDrive;
import swervelib.SwerveDriveTest;
import swervelib.SwerveModule;
import swervelib.math.SwerveMath;
import swervelib.parser.SwerveDriveConfiguration;
import swervelib.parser.SwerveParser;
import swervelib.telemetry.SwerveDriveTelemetry;

/**
 * The swerve drivetrain. Wraps a YAGSL {@link SwerveDrive}, configures PathPlanner for autonomous
 * driving and corrects odometry using two Limelight cameras.
 */
public class SwerveDriveSubsystem extends SubsystemBase {
  private final SwerveDrive swerveDrive;

  private static SwerveDriveSubsystem m_instance;

  private static final String LIMELIGHT_A_NAME = "limelight-a";
  private static final String LIMELIGHT_B_NAME = "limelight-c";
  // Driver-selected speed mode.
  private boolean fastMode = false;

  // Timestamp of the last frame fused from each camera, so a frame is only used once.
  private final Map<String, Double> lastVisionTimestamps = new HashMap<>();

  /**
   * Initialize {@link SwerveDrive} with the directory provided.
   *
   * @param directory Directory of swerve drive config files.
   */
  private SwerveDriveSubsystem(File directory) {
    // Placeholder pose used until an auto or vision provides a better one. blueAlliance is
    // hard-coded, so the red-side pose is always used.
    boolean blueAlliance = false;
    Pose2d startingPose =
        blueAlliance
            ? new Pose2d(new Translation2d(Meter.of(1), Meter.of(4)), Rotation2d.fromDegrees(0))
            : new Pose2d(new Translation2d(Meter.of(16), Meter.of(4)), Rotation2d.fromDegrees(180));
    // Configure the Telemetry before creating the SwerveDrive to avoid unnecessary
    // objects being created.
    SwerveDriveTelemetry.verbosity = SwerveDriveTelemetry.TelemetryVerbosity.POSE;
    try {
      swerveDrive =
          new SwerveParser(directory)
              .createSwerveDrive(SwerveDriveConstants.MAX_SPEED, startingPose);
      // Alternative method if you don't want to supply the conversion factor via JSON
      // files.
      // swerveDrive = new SwerveParser(directory).createSwerveDrive(maximumSpeed,
      // angleConversionFactor, driveConversionFactor);
    } catch (Exception e) {
      throw new RuntimeException(e);
    }
    swerveDrive.setHeadingCorrection(
        false); // Heading correction should only be used while controlling the robot
    // via angle.
    swerveDrive.setCosineCompensator(
        false); // !SwerveDriveTelemetry.isSimulation); // Disables cosine compensation
    // for simulations since it causes discrepancies not seen in real life.
    swerveDrive.setAngularVelocityCompensation(
        true, true,
        0.1); // Correct for skew that gets worse as angular velocity increases. Start with a
    // coefficient of 0.1.
    swerveDrive.setModuleEncoderAutoSynchronize(
        false, 1); // Enable if you want to resynchronize your absolute encoders and motor encoders
    // periodically when they are not moving.
    // swerveDrive.pushOffsetsToEncoders(); // Set the absolute encoder to be used
    // over the internal encoder and push the offsets onto it. Throws warning if not
    // possible

    // Must run after the swerve drive exists, since both depend on it.
    setupPathPlanner();
    setupLimelight();
  }

  /**
   * @param s true for fast mode, false for normal
   * @return instant command that selects the drive speed mode
   */
  public Command setSpeedCommand(boolean s) {
    return Commands.runOnce(() -> fastMode = s);
  }

  /**
   * @return true if fast mode is selected
   */
  public boolean getSpeedMode() {
    return fastMode;
  }

  /** Returns the single instance, creating it from deploy/swerve on first use. */
  public static SwerveDriveSubsystem getInstance() {
    if (m_instance == null) {
      m_instance = new SwerveDriveSubsystem(new File(Filesystem.getDeployDirectory(), "swerve"));
    }

    return m_instance;
  }

  /** Setup AutoBuilder for PathPlanner. */
  private void setupPathPlanner() {
    // Load the RobotConfig from the GUI settings. You should probably
    // store this in your Constants file
    RobotConfig config;
    try {
      config = RobotConfig.fromGUISettings();

      final boolean enableFeedforward = true;
      // Configure AutoBuilder last
      AutoBuilder.configure(
          this::getPose,
          // Robot pose supplier
          this::resetOdometry,
          // Method to reset odometry (will be called if your auto has a starting pose)
          this::getRobotVelocity,
          // ChassisSpeeds supplier. MUST BE ROBOT RELATIVE
          (speedsRobotRelative, moduleFeedForwards) -> {
            if (enableFeedforward) {
              swerveDrive.drive(
                  speedsRobotRelative,
                  swerveDrive.kinematics.toSwerveModuleStates(speedsRobotRelative),
                  moduleFeedForwards.linearForces());
            } else {
              swerveDrive.setChassisSpeeds(speedsRobotRelative);
            }
          },
          // Method that will drive the robot given ROBOT RELATIVE ChassisSpeeds. Also
          // optionally
          // outputs individual module feedforwards
          new PPHolonomicDriveController(
              // PPHolonomicController is the built in path following controller for holonomic
              // drive
              // trains
              new PIDConstants(3.0, 0.0, 0.0),
              // Translation PID constants
              new PIDConstants(3.0, 0.0, 0.0)
              // Rotation PID constants
              ),
          config,
          // The robot configuration
          () -> {
            // Boolean supplier that controls when the path will be mirrored for the red
            // alliance
            // This will flip the path being followed to the red side of the field.
            // THE ORIGIN WILL REMAIN ON THE BLUE SIDE

            var alliance = DriverStation.getAlliance();
            if (alliance.isPresent()) {
              return alliance.get() == DriverStation.Alliance.Red;
            }
            return false;
          },
          this
          // Reference to this subsystem to set requirements
          );

    } catch (Exception e) {
      // Handle exception as needed
      e.printStackTrace();
    }

    // Preload PathPlanner Path finding
    // IF USING CUSTOM PATHFINDER ADD BEFORE THIS LINE
    CommandScheduler.getInstance().schedule(PathfindingCommand.warmupCommand());
  }

  /** Lets each camera pipeline control its own LEDs. */
  private void setupLimelight() {
    LimelightHelpers.setLEDMode_PipelineControl(LIMELIGHT_A_NAME);
    LimelightHelpers.setLEDMode_PipelineControl(LIMELIGHT_B_NAME);
  }

  /**
   * Command to characterize the robot drive motors using SysId
   *
   * @return SysId Drive Command
   */
  public Command sysIdDriveMotorCommand() {
    return SwerveDriveTest.generateSysIdCommand(
        SwerveDriveTest.setDriveSysIdRoutine(new Config(), this, swerveDrive, 12, true),
        3.0,
        5.0,
        3.0);
  }

  /**
   * Command to characterize the robot angle motors using SysId
   *
   * @return SysId Angle Command
   */
  public Command sysIdAngleMotorCommand() {
    return SwerveDriveTest.generateSysIdCommand(
        SwerveDriveTest.setAngleSysIdRoutine(new Config(), this, swerveDrive), 3.0, 5.0, 3.0);
  }

  /**
   * Returns a Command that centers the modules of the SwerveDrive subsystem.
   *
   * @return a Command that centers the modules of the SwerveDrive subsystem
   */
  public Command centerModulesCommand() {
    return run(
        () -> {
          for (SwerveModule module : swerveDrive.getModules()) {
            module.setAngle(0.0);
          }
        });
  }

  /**
   * Returns a Command that tells the robot to drive forward until the command ends.
   *
   * @return a Command that tells the robot to drive forward until the command ends
   */
  public Command driveForward() {
    return run(() -> {
          swerveDrive.drive(new Translation2d(1, 0), 0, false, false);
        })
        .finallyDo(() -> swerveDrive.drive(new Translation2d(0, 0), 0, false, false));
  }

  /**
   * Returns a Command that tells the robot to drive backward until the command ends.
   *
   * @return a Command that tells the robot to drive backward until the command ends
   */
  public Command driveBackward() {
    return run(() -> {
          swerveDrive.drive(new Translation2d(-1, 0), 0, false, false);
        })
        .finallyDo(() -> swerveDrive.drive(new Translation2d(0, 0), 0, false, false));
  }

  /**
   * Returns a Command that tells the robot to drive left until the command ends.
   *
   * @return a Command that tells the robot to drive left until the command ends
   */
  public Command driveLeft() {
    return run(() -> {
          swerveDrive.drive(new Translation2d(0, 1), 0, false, false);
        })
        .finallyDo(() -> swerveDrive.drive(new Translation2d(0, 0), 0, false, false));
  }

  /**
   * Returns a Command that tells the robot to drive right until the command ends.
   *
   * @return a Command that tells the robot to drive right until the command ends
   */
  public Command driveRight() {
    return run(() -> {
          swerveDrive.drive(new Translation2d(0, -1), 0, false, false);
        })
        .finallyDo(() -> swerveDrive.drive(new Translation2d(0, 0), 0, false, false));
  }

  /**
   * Command to drive the robot using translative values and heading as angular velocity.
   *
   * @param translationX Translation in the X direction. Cubed for smoother controls.
   * @param translationY Translation in the Y direction. Cubed for smoother controls.
   * @param angularRotationX Angular velocity of the robot to set. Cubed for smoother controls.
   * @return Drive command.
   */
  public Command driveCommand(
      DoubleSupplier translationX, DoubleSupplier translationY, DoubleSupplier angularRotationX) {
    return run(
        () -> {
          // Make the robot move
          swerveDrive.drive(
              SwerveMath.scaleTranslation(
                  new Translation2d(
                      translationX.getAsDouble() * swerveDrive.getMaximumChassisVelocity(),
                      translationY.getAsDouble() * swerveDrive.getMaximumChassisVelocity()),
                  0.8),
              Math.pow(angularRotationX.getAsDouble(), 3)
                  * swerveDrive.getMaximumChassisAngularVelocity(),
              true,
              false);
        });
  }

  /**
   * Command to drive the robot using translative values and heading as a setpoint.
   *
   * @param translationX Translation in the X direction. Cubed for smoother controls.
   * @param translationY Translation in the Y direction. Cubed for smoother controls.
   * @param headingX Heading X to calculate angle of the joystick.
   * @param headingY Heading Y to calculate angle of the joystick.
   * @return Drive command.
   */
  public Command driveCommand(
      DoubleSupplier translationX,
      DoubleSupplier translationY,
      DoubleSupplier headingX,
      DoubleSupplier headingY) {
    // swerveDrive.setHeadingCorrection(true); // Normally you would want heading
    // correction for this kind of control.
    return run(
        () -> {
          Translation2d scaledInputs =
              SwerveMath.scaleTranslation(
                  new Translation2d(translationX.getAsDouble(), translationY.getAsDouble()), 0.8);

          // Make the robot move
          driveFieldOriented(
              swerveDrive.swerveController.getTargetSpeeds(
                  scaledInputs.getX(),
                  scaledInputs.getY(),
                  headingX.getAsDouble(),
                  headingY.getAsDouble(),
                  swerveDrive.getOdometryHeading().getRadians(),
                  swerveDrive.getMaximumChassisVelocity()));
        });
  }

  /**
   * The primary method for controlling the drivebase. Takes a {@link Translation2d} and a rotation
   * rate, and calculates and commands module states accordingly. Can use either open-loop or
   * closed-loop velocity control for the wheel velocities. Also has field- and robot-relative
   * modes, which affect how the translation vector is used.
   *
   * @param translation {@link Translation2d} that is the commanded linear velocity of the robot, in
   *     meters per second. In robot-relative mode, positive x is torwards the bow (front) and
   *     positive y is torwards port (left). In field-relative mode, positive x is away from the
   *     alliance wall (field North) and positive y is torwards the left wall when looking through
   *     the driver station glass (field West).
   * @param rotation Robot angular rate, in radians per second. CCW positive. Unaffected by
   *     field/robot relativity.
   * @param fieldRelative Drive mode. True for field-relative, false for robot-relative.
   */
  public void drive(Translation2d translation, double rotation, boolean fieldRelative) {
    swerveDrive.drive(
        translation,
        rotation,
        fieldRelative,
        false); // Open loop is disabled since it shouldn't be used most of the time.
  }

  /**
   * Drive the robot given a chassis field oriented velocity.
   *
   * @param velocity Velocity according to the field.
   */
  public void driveFieldOriented(ChassisSpeeds velocity) {
    swerveDrive.driveFieldOriented(velocity);
  }

  /**
   * Drive the robot given a chassis field oriented velocity.
   *
   * @param velocity Velocity according to the field.
   */
  public Command driveFieldOriented(Supplier<ChassisSpeeds> velocity) {
    return run(
        () -> {
          swerveDrive.driveFieldOriented(velocity.get());
        });
  }

  /**
   * Drive according to the chassis robot oriented velocity.
   *
   * @param velocity Robot oriented {@link ChassisSpeeds}
   */
  public void drive(ChassisSpeeds velocity) {
    swerveDrive.drive(velocity);
  }

  /**
   * Resets odometry to the given pose. Gyro angle and module positions do not need to be reset when
   * calling this method. However, if either gyro angle or module position is reset, this must be
   * called in order for odometry to keep working.
   *
   * @param initialHolonomicPose The pose to set the odometry to
   */
  public void resetOdometry(Pose2d initialHolonomicPose) {
    swerveDrive.resetOdometry(initialHolonomicPose);
  }

  /**
   * Gets the current pose (position and rotation) of the robot, as reported by odometry.
   *
   * @return The robot's pose
   */
  public Pose2d getPose() {
    return swerveDrive.getPose();
  }

  /**
   * Set chassis speeds with closed-loop velocity control.
   *
   * @param chassisSpeeds Chassis Speeds to set.
   */
  public void setChassisSpeeds(ChassisSpeeds chassisSpeeds) {
    swerveDrive.setChassisSpeeds(chassisSpeeds);
  }

  /**
   * Post the trajectory to the field.
   *
   * @param trajectory The trajectory to post.
   */
  public void postTrajectory(Trajectory trajectory) {
    swerveDrive.postTrajectory(trajectory);
  }

  /**
   * Resets the gyro angle to zero and resets odometry to the same position, but facing toward 0.
   */
  public void zeroGyro() {
    swerveDrive.zeroGyro();
  }

  /**
   * Checks if the alliance is red, defaults to false if alliance isn't available.
   *
   * @return true if the red alliance, false if blue. Defaults to false if none is available.
   */
  public boolean isRedAlliance() {
    var alliance = DriverStation.getAlliance();
    return alliance.isPresent() ? alliance.get() == DriverStation.Alliance.Red : false;
  }

  /**
   * This will zero (calibrate) the robot to assume the current position is facing forward
   *
   * <p>If red alliance rotate the robot 180 after the drviebase zero command
   */
  public void zeroGyroWithAlliance() {
    if (isRedAlliance()) {
      swerveDrive.setGyroOffset(
          swerveDrive
              .getGyro()
              .getRawRotation3d()
              .minus(new Rotation3d(new Rotation2d(Degrees.of(180)))));

      resetOdometry(new Pose2d(getPose().getTranslation(), Rotation2d.fromDegrees(180)));
    } else {
      zeroGyro();
    }
  }

  /**
   * Sets the drive motors to brake/coast mode.
   *
   * @param brake True to set motors to brake mode, false for coast.
   */
  public void setMotorBrake(boolean brake) {
    swerveDrive.setMotorIdleMode(brake);
  }

  /**
   * Gets the current yaw angle of the robot, as reported by the swerve pose estimator in the
   * underlying drivebase. Note, this is not the raw gyro reading, this may be corrected from calls
   * to resetOdometry().
   *
   * @return The yaw angle
   */
  public Rotation2d getHeading() {
    return getPose().getRotation();
  }

  /**
   * Get the chassis speeds based on controller input of 2 joysticks. One for speeds in which
   * direction. The other for the angle of the robot.
   *
   * @param xInput X joystick input for the robot to move in the X direction.
   * @param yInput Y joystick input for the robot to move in the Y direction.
   * @param headingX X joystick which controls the angle of the robot.
   * @param headingY Y joystick which controls the angle of the robot.
   * @return {@link ChassisSpeeds} which can be sent to the Swerve Drive.
   */
  public ChassisSpeeds getTargetSpeeds(
      double xInput, double yInput, double headingX, double headingY) {
    Translation2d scaledInputs = SwerveMath.cubeTranslation(new Translation2d(xInput, yInput));
    return swerveDrive.swerveController.getTargetSpeeds(
        scaledInputs.getX(),
        scaledInputs.getY(),
        headingX,
        headingY,
        getHeading().getRadians(),
        SwerveDriveConstants.MAX_SPEED);
  }

  /**
   * Get the chassis speeds based on controller input of 1 joystick and one angle. Control the robot
   * at an offset of 90deg.
   *
   * @param xInput X joystick input for the robot to move in the X direction.
   * @param yInput Y joystick input for the robot to move in the Y direction.
   * @param angle The angle in as a {@link Rotation2d}.
   * @return {@link ChassisSpeeds} which can be sent to the Swerve Drive.
   */
  public ChassisSpeeds getTargetSpeeds(double xInput, double yInput, Rotation2d angle) {
    Translation2d scaledInputs = SwerveMath.cubeTranslation(new Translation2d(xInput, yInput));

    return swerveDrive.swerveController.getTargetSpeeds(
        scaledInputs.getX(),
        scaledInputs.getY(),
        angle.getRadians(),
        getHeading().getRadians(),
        SwerveDriveConstants.MAX_SPEED);
  }

  /**
   * Gets the current field-relative velocity (x, y and omega) of the robot
   *
   * @return A ChassisSpeeds object of the current field-relative velocity
   */
  public ChassisSpeeds getFieldVelocity() {
    return swerveDrive.getFieldVelocity();
  }

  /**
   * Gets the current velocity (x, y and omega) of the robot
   *
   * @return A {@link ChassisSpeeds} object of the current velocity
   */
  public ChassisSpeeds getRobotVelocity() {
    return swerveDrive.getRobotVelocity();
  }

  /**
   * Get the {@link SwerveController} in the swerve drive.
   *
   * @return {@link SwerveController} from the {@link SwerveDrive}.
   */
  public SwerveController getSwerveController() {
    return swerveDrive.swerveController;
  }

  /**
   * Get the {@link SwerveDriveConfiguration} object.
   *
   * @return The {@link SwerveDriveConfiguration} fpr the current drive.
   */
  public SwerveDriveConfiguration getSwerveDriveConfiguration() {
    return swerveDrive.swerveDriveConfiguration;
  }

  /** Lock the swerve drive to prevent it from moving. */
  public void lock() {
    swerveDrive.lockPose();
  }

  /**
   * Gets the current pitch angle of the robot, as reported by the imu.
   *
   * @return The heading as a {@link Rotation2d} angle
   */
  public Rotation2d getPitch() {
    return swerveDrive.getPitch();
  }

  /**
   * Gets the swerve drive object.
   *
   * @return {@link SwerveDrive}
   */
  public SwerveDrive getSwerveDrive() {
    return swerveDrive;
  }

  /** Feeds both cameras into the pose estimator. */
  private void localize() {
    addLimelightMeasurement(LIMELIGHT_A_NAME);
    addLimelightMeasurement(LIMELIGHT_B_NAME);
  }

  /**
   * Adds one camera's pose estimate to odometry if it passes the quality filter:
   *
   * <ul>
   *   <li>it is a new camera frame (each frame is only added once),
   *   <li>at least one tag is visible and the pose is on the field,
   *   <li>the robot is not spinning too fast,
   *   <li>average tag distance under 6 m and at least one tag with ambiguity under 0.6,
   *   <li>single-tag frames must also have low ambiguity and a heading that agrees with the gyro.
   * </ul>
   */
  private void addLimelightMeasurement(String limelightName) {
    PoseEstimate poseEstimate = LimelightHelpers.getBotPoseEstimate_wpiBlue(limelightName);
    boolean accepted = isVisionEstimateUsable(limelightName, poseEstimate);
    SmartDashboard.putBoolean("Vision/" + limelightName + "/accepted", accepted);

    if (accepted) {
      // Trust x / y less the farther away the tags are. The huge heading deviation makes odometry
      // effectively ignore the camera's rotation.
      double scalar = SwerveDriveConstants.BASE_STD_DEV * Math.pow(poseEstimate.avgTagDist, 2);
      swerveDrive.setVisionMeasurementStdDevs(VecBuilder.fill(scalar, scalar, 9999999));
      swerveDrive.addVisionMeasurement(poseEstimate.pose, poseEstimate.timestampSeconds);
    }
  }

  /**
   * Quality filter for {@link #addLimelightMeasurement(String)}. Also remembers the frame timestamp
   * so the same frame is never fused twice.
   */
  private boolean isVisionEstimateUsable(String limelightName, PoseEstimate poseEstimate) {
    // No data from this camera yet (or it is unplugged).
    if (poseEstimate == null
        || poseEstimate.tagCount < 1
        || poseEstimate.rawFiducials.length == 0) {
      return false;
    }

    // The camera only publishes ~20-50 new frames a second, but this runs every loop. Without this
    // check the same frame was added again and again, so odometry trusted it several times over.
    // A camera that stops updating also keeps returning its last frame.
    double lastTimestamp = lastVisionTimestamps.getOrDefault(limelightName, -1.0);
    if (poseEstimate.timestampSeconds <= lastTimestamp) {
      return false;
    }
    lastVisionTimestamps.put(limelightName, poseEstimate.timestampSeconds);

    // A pose outside the field (or exactly 0, 0) is always wrong.
    Pose2d visionPose = poseEstimate.pose;
    double margin = SwerveDriveConstants.VISION_FIELD_MARGIN_METERS;
    if (visionPose.getX() < -margin
        || visionPose.getX() > FieldConstants.FIELD_LENGTH + margin
        || visionPose.getY() < -margin
        || visionPose.getY() > FieldConstants.FIELD_WIDTH + margin
        || (visionPose.getX() == 0.0 && visionPose.getY() == 0.0)) {
      return false;
    }

    // Spinning fast blurs the image and makes the frame timestamp matter a lot more.
    if (Math.abs(getRobotVelocity().omegaRadiansPerSecond)
        > SwerveDriveConstants.VISION_MAX_ANGULAR_VELOCITY_RAD_PER_SEC) {
      return false;
    }

    // Lowest (best) ambiguity among the visible tags.
    double minTagAmbiguity = Double.POSITIVE_INFINITY;
    for (LimelightHelpers.RawFiducial fiducial : poseEstimate.rawFiducials) {
      minTagAmbiguity = Math.min(minTagAmbiguity, fiducial.ambiguity);
    }

    if (poseEstimate.avgTagDist >= 6 || minTagAmbiguity >= 0.6) {
      return false;
    }

    if (poseEstimate.tagCount == 1) {
      // A single tag can "flip" to a mirror-image solution that is a meter or more off. Those
      // flips have high ambiguity and a heading that disagrees with the gyro, so reject both.
      double headingErrorDeg = Math.abs(visionPose.getRotation().minus(getHeading()).getDegrees());
      SmartDashboard.putNumber("Vision/" + limelightName + "/headingError (deg)", headingErrorDeg);
      if (minTagAmbiguity >= SwerveDriveConstants.VISION_SINGLE_TAG_MAX_AMBIGUITY
          || headingErrorDeg > SwerveDriveConstants.VISION_SINGLE_TAG_MAX_HEADING_ERROR_DEG) {
        return false;
      }
    }

    return true;
  }

  @Override
  public void periodic() {
    SmartDashboard.putBoolean("fastMode", fastMode);
    localize();
  }

  /**
   * Same as {@link #getFieldVelocity()} (a measured velocity, despite the name). Currently unused.
   */
  public ChassisSpeeds getFieldSetpointVelocity() {
    return swerveDrive.getFieldVelocity();
  }

  /** Same as {@link #getHeading()}. Currently unused. */
  public Rotation2d getRotation() {
    return swerveDrive.getPose().getRotation();
  }
}
