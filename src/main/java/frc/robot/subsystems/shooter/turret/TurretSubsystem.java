package frc.robot.subsystems.shooter.turret;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.Second;
import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Volts;

import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.FieldConstants;
import frc.robot.subsystems.swervedrive.SwerveDriveSubsystem;
import java.util.function.Supplier;
import yams.gearing.GearBox;
import yams.gearing.MechanismGearing;
import yams.mechanisms.positional.Pivot;
import yams.motorcontrollers.SmartMotorController;
import yams.motorcontrollers.SmartMotorControllerConfig;
import yams.motorcontrollers.remote.TalonFXWrapper;

/**
 * The rotating turret that aims the shooter. A CANcoder provides the external position reference,
 * and the driver can trim the aim with {@link #turretOffset}.
 */
public class TurretSubsystem extends SubsystemBase {
  private static TurretSubsystem m_instance;

  private final TalonFX m_turretMotor;
  private final SmartMotorControllerConfig m_motorConfig;
  private final SmartMotorController m_motor;
  private final CANcoder m_cancoder;
  private final Pivot m_turret;

  // Driver trim added to the calculated aim angle.
  public Angle turretOffset;

  // 2D version of the turret mounting position, built once and reused.
  private static final Transform2d ROBOT_TO_TURRET_2D =
      new Transform2d(
          TurretConstants.ROBOT_TO_TURRET.getTranslation().toTranslation2d(),
          TurretConstants.ROBOT_TO_TURRET.getRotation().toRotation2d());

  private TurretSubsystem() {
    m_turretMotor = new TalonFX(TurretConstants.CAN_ID);
    // CANcoder (CAN ID 6) geared 3:5 to the turret; the zero offset is scaled by the same ratio.
    m_cancoder = new CANcoder(6);
    m_motorConfig =
        TurretConstants.SMC_CONFIG
            .withSubsystem(this)
            .withExternalEncoder(m_cancoder)
            .withExternalEncoderGearing(new MechanismGearing(GearBox.fromStages("3:5")))
            .withExternalEncoderZeroOffset(Degrees.of(164.3f * 3f / 5f));
    m_motor = new TalonFXWrapper(m_turretMotor, TurretConstants.MOTOR, m_motorConfig);
    m_turret = new Pivot(TurretConstants.PIVOT_CONFIG, m_motor);
    turretOffset = TurretConstants.DEFAULT_OFFSET_ANGLE;
  }

  /** Returns the single instance, creating it on first use. */
  public static TurretSubsystem getInstance() {
    if (m_instance == null) {
      m_instance = new TurretSubsystem();
    }
    return m_instance;
  }

  /**
   * Returns the turret's estimated pose in the field frame based on the robot's current pose and
   * the fixed turret offset from the robot center.
   *
   * @return Field-relative pose of the turret mounting point.
   */
  public static Pose2d getPose() {
    return getPose(SwerveDriveSubsystem.getInstance().getPose());
  }

  /**
   * Returns the turret's estimated pose in the field frame based on the given robot pose and the
   * fixed turret offset from the robot center.
   *
   * @param robotPose Pose of the robot in the field coordinate system.
   * @return Field-relative pose of the turret mounting point.
   */
  public static Pose2d getPose(Pose2d robotPose) {
    return robotPose.plus(ROBOT_TO_TURRET_2D);
  }

  /**
   * Computes the turret's linear and angular velocity in the field frame from the robot's chassis
   * motion and the turret's own motor rotation rate.
   *
   * @param robotVelocity Current chassis velocity in the robot frame.
   * @param robotAngle Current robot heading used to rotate the turret offset into the field frame.
   * @return Turret velocity in field coordinates.
   */
  public ChassisSpeeds getVelocity(ChassisSpeeds robotVelocity, Angle robotAngle) {
    Translation2d rRobot =
        TurretConstants.ROBOT_TO_TURRET.getTranslation().toTranslation2d(); // in robot frame
    Translation2d rWorld =
        rRobot.rotateBy(Rotation2d.fromRadians(robotAngle.in(Radians))); // rotate into field
    // frame

    double omega = robotVelocity.omegaRadiansPerSecond; // robot yaw rate (rad/s)

    // rotational linear velocity at turret (v_rot = ω × r_world)
    double vRotX = -omega * rWorld.getY();
    double vRotY = omega * rWorld.getX();

    // final turret linear velocity in field frame
    double turretVx = robotVelocity.vxMetersPerSecond + vRotX;
    double turretVy = robotVelocity.vyMetersPerSecond + vRotY;

    // turret angular velocity in field frame
    double turretOmega = omega + m_motor.getMechanismVelocity().in(RadiansPerSecond);

    return new ChassisSpeeds(turretVx, turretVy, turretOmega);
  }

  /**
   * Drives the turret in open-loop at the given duty cycle.
   *
   * @param dutyCycle Output fraction in [-1, 1]. Positive values move the turret in the positive
   *     direction.
   * @return Command that runs while scheduled and stops when interrupted.
   */
  public Command setDutyCycle(double dutyCycle) {
    return m_turret.set(dutyCycle);
  }

  /**
   * Moves the turret to a fixed angle. The motor keeps holding it after the command ends.
   *
   * @param angle target turret angle
   * @return command that ends once the turret is within tolerance
   */
  public Command setAngle(Angle angle) {
    return m_turret.runTo(angle, TurretConstants.TOLERANCE);
  }

  /**
   * Like {@link #setAngle(Angle)}, but takes the target from a supplier. The setpoint is read once
   * when the command starts; for continuous aiming use {@link #setAngleSetpoint(Angle)} every loop.
   *
   * @param angle source of the target angle
   * @return command that ends once the turret is within tolerance
   */
  public Command setAngle(Supplier<Angle> angle) {
    return m_turret.runTo(angle, TurretConstants.TOLERANCE);
  }

  /**
   * Sets the turret's mechanism position setpoint without creating a command.
   *
   * @param measure Desired turret angle reference.
   */
  public void setAngleSetpoint(Angle measure) {
    m_turret.setMechanismPositionSetpoint(measure);
  }

  /**
   * @return measured turret angle
   */
  public Angle getAngle() {
    return m_turret.getAngle();
  }

  /**
   * @return active setpoint, or zero if there is none
   */
  public Angle getAngleSetpoint() {
    return m_turret.getMechanismSetpoint().orElse(Degrees.of(0.0));
  }

  /** 3D pose of the turret for visualization. */
  public Pose3d getPose3d() {
    // Temporarily use setpoint to simulate pose3d instead of measurement (due to
    // YAMS simulation
    // bug)
    return new Pose3d(
        new Translation3d(0.144, -0.152, 0.359),
        new Rotation3d(0.0, 0.0, getAngleSetpoint().in(Radians)));
  }

  /**
   * Stops the turret by disabling closed-loop control and commanding zero duty cycle.
   *
   * @return A one-shot command that stops the mechanism.
   */
  public Command stop() {
    return this.runOnce(() -> m_motor.stopClosedLoopController()).andThen(setDutyCycle(0));
  }

  /**
   * Runs a SysId routine on the turret mechanism. This command will run a series of quasistatic and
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
                Volts.of(1).per(Second),
                // The step voltage output used for dynamic test routines. Defaults to 7 volts
                // if left null.
                Volts.of(1),
                // Safety timeout for the test routine commands. Defaults to 10 seconds if
                // left null.
                Seconds.of(3),
                // Log state with Phoenix SignalLogger class
                (state) -> SignalLogger.writeString("state", state.toString())),
            new SysIdRoutine.Mechanism(
                (volts) -> m_turretMotor.setControl(m_voltReq.withOutput(volts.in(Volts))),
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

  /**
   * @return true if an angle setpoint is active and the turret is within tolerance of it
   */
  public boolean isAtSetpoint() {
    return isAtSetpoint(getAngle());
  }

  /**
   * Same check as {@link Pivot#isNear(Angle, Angle)} (current angle within tolerance of the
   * setpoint), but evaluated against an already-read angle so callers that also need the angle
   * don't refresh the position signal twice, and without allocating a throwaway Trigger.
   */
  private boolean isAtSetpoint(Angle currentAngle) {
    return m_turret
        .getMechanismSetpoint()
        .map(setpoint -> currentAngle.isNear(setpoint, TurretConstants.TOLERANCE))
        .orElse(false);
  }

  /**
   * @return distance from the turret to this alliance's hub
   */
  public Distance getDistanceToHub() {
    return Meters.of(
        getPose()
            .getTranslation()
            .getDistance(
                SwerveDriveSubsystem.getInstance().isRedAlliance()
                    ? FieldConstants.RED_HUB_CENTER
                    : FieldConstants.BLUE_HUB_CENTER));
  }

  /**
   * @param turretPose field pose to measure from
   * @return distance from that pose to this alliance's hub
   */
  public Distance getDistanceToHub(Pose2d turretPose) {
    return Meters.of(
        turretPose
            .getTranslation()
            .getDistance(
                SwerveDriveSubsystem.getInstance().isRedAlliance()
                    ? FieldConstants.RED_HUB_CENTER
                    : FieldConstants.BLUE_HUB_CENTER));
  }

  /**
   * @return instant command that adds 2 degrees to the aim trim
   */
  public Command moveTurretOffsetLeft() {
    return Commands.runOnce(() -> plusTurretOffset(2));
  }

  /**
   * @return instant command that subtracts 2 degrees from the aim trim
   */
  public Command moveTurretOffsetRight() {
    return Commands.runOnce(() -> plusTurretOffset(-2));
  }

  /**
   * @return instant command that restores the default aim trim
   */
  public Command resetTurretOffset() {
    return Commands.runOnce(() -> turretOffset = TurretConstants.DEFAULT_OFFSET_ANGLE);
  }

  /**
   * @param measure amount to add to the aim trim, in degrees
   */
  public void plusTurretOffset(double measure) {
    turretOffset = turretOffset.plus(Degrees.of(measure));
  }

  /** Publishes this mechanism's state to the dashboard. */
  @Override
  public void periodic() {
    // Library telemetry is skipped on a real field to save loop time and bandwidth. Checked live
    // because the FMS is not yet attached when the mechanism configs are built.
    if (!DriverStation.isFMSAttached()) {
      m_turret.updateTelemetry();
    }

    // Read the angle and pose once and use them for all published values.
    Angle angle = getAngle();
    Pose2d turretPose = getPose();

    SmartDashboard.putNumber("TurretMech/setpoint (deg)", getAngleSetpoint().in(Degrees));
    SmartDashboard.putNumber("TurretMech/position (deg)", angle.in(Degrees));

    SmartDashboard.putBoolean("TurretMech/isAtSetpoint", isAtSetpoint(angle));

    SmartDashboard.putNumber("TurretMech/turret-pose-x", turretPose.getX());

    SmartDashboard.putNumber("TurretMech/turret-pose-y", turretPose.getY());

    SmartDashboard.putNumber("TurretMech/turret-offset", turretOffset.in(Degrees));
  }

  /** Advances the physics simulation. */
  @Override
  public void simulationPeriodic() {
    m_turret.simIterate();
  }
}
