package frc.robot.utils;

import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.path.PathPlannerPath;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArrayPublisher;
import edu.wpi.first.wpilibj.DriverStation;
import java.util.ArrayList;
import java.util.List;

/** Dashboard helpers for autonomous routines. */
public class AutoHelper {
  private static final StructArrayPublisher<Pose2d> autoPathPublisher =
      NetworkTableInstance.getDefault()
          .getStructArrayTopic("/PathPlanner/selectedAuto", Pose2d.struct)
          .publish();

  // The last auto / alliance combination published successfully. Loading an auto reads files from
  // disk, which is too slow to repeat every loop, so it is only reloaded when one of these changes.
  private static String lastPublishedAutoName = null;
  private static boolean lastPublishedRedAlliance = false;

  /**
   * Publishes all of an auto's path poses as one list, mirrored when on the red alliance. If
   * loading fails, the error is reported and it is retried on the next call.
   *
   * @param autoName name of the .auto file, without the extension
   */
  public static void publishAutoPath(String autoName) {
    boolean redAlliance =
        DriverStation.getAlliance()
            .map(alliance -> alliance == DriverStation.Alliance.Red)
            .orElse(false);

    if (autoName.equals(lastPublishedAutoName) && redAlliance == lastPublishedRedAlliance) {
      return;
    }

    try {
      List<Pose2d> combinedPoses = new ArrayList<>();

      for (PathPlannerPath path : PathPlannerAuto.getPathGroupFromAutoFile(autoName)) {

        PathPlannerPath displayPath = redAlliance ? path.mirrorPath() : path;
        combinedPoses.addAll(displayPath.getPathPoses());
      }

      autoPathPublisher.set(combinedPoses.toArray(Pose2d[]::new));

      lastPublishedAutoName = autoName;
      lastPublishedRedAlliance = redAlliance;
    } catch (Exception e) {
      DriverStation.reportError("Could not load auto paths: " + e.getMessage(), e.getStackTrace());
    }
  }
}
