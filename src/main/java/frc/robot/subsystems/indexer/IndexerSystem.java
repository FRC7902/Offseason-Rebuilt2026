package frc.robot.subsystems.indexer;

import static edu.wpi.first.units.Units.RPM;

import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.indexer.belt.IndexerBeltConstants;
import frc.robot.subsystems.indexer.belt.IndexerBeltSubsystem;
import frc.robot.subsystems.indexer.feeder.FeederConstants;
import frc.robot.subsystems.indexer.feeder.FeederSubsystem;
import frc.robot.subsystems.indexer.roller_floor.RollerFloorConstants;
import frc.robot.subsystems.indexer.roller_floor.RollerFloorSubsystem;
import frc.robot.subsystems.indexer.vertical_roller.VerticalRollerConstants;
import frc.robot.subsystems.indexer.vertical_roller.VerticalRollerSubsystem;

/**
 * Coordinates the four mechanisms that carry fuel from the hopper to the shooter: roller floor,
 * indexer belt, vertical roller and feeder.
 */
public class IndexerSystem extends SubsystemBase {
  private final IndexerBeltSubsystem m_indexerBelt;
  private final FeederSubsystem m_feeder;
  private final RollerFloorSubsystem m_rollerFloor;
  private final VerticalRollerSubsystem m_verticalRoller;

  // Roller floor speeds checked by the routines below. "Stuck" is under 15% of feeding speed.
  private static final AngularVelocity STUCK_SPEED_THRESHOLD =
      RollerFloorConstants.FEEDING_SPEED.times(0.15);
  private static final AngularVelocity STORE_STOPPED_SPEED_THRESHOLD = RPM.of(50);

  public IndexerSystem(
      IndexerBeltSubsystem indexerBelt,
      FeederSubsystem feeder,
      RollerFloorSubsystem rollerFloor,
      VerticalRollerSubsystem verticalRoller) {
    m_indexerBelt = indexerBelt;
    m_feeder = feeder;
    m_rollerFloor = rollerFloor;
    m_verticalRoller = verticalRoller;
  }

  /**
   * @return true if the roller floor is turning too slowly, meaning fuel is likely jammed
   */
  public boolean isStuck() {
    return m_rollerFloor.getVelocity().lt(STUCK_SPEED_THRESHOLD);
  }

  /**
   * @return true if the roller floor is spinning backward
   */
  public boolean isReversing() {
    return m_rollerFloor.getVelocity().lt(RollerFloorConstants.IS_REVERSING_SPEED_MIN);
  }

  /**
   * @return command that runs the roller floor in reverse until interrupted
   */
  public Command reverseRollerFloor() {
    return m_rollerFloor.setDutyCycle(-1);
  }

  /**
   * Feeds fuel into the shooter and clears jams automatically.
   *
   * <p>First, all four mechanisms run open-loop for 0.25 s to get fuel moving. Then this cycle
   * repeats: bring the roller floor to feeding speed (up to 1 s), wait until it stalls, reverse it
   * for 0.1 s, then wait (up to 1 s) until it is seen reversing. The other three mechanisms are not
   * commanded again, so they are expected to hold their last output.
   *
   * @return command that runs until interrupted
   */
  public Command feedFuel() {
    return Commands.sequence(
        Commands.parallel(
                m_indexerBelt.setDutyCycle(IndexerBeltConstants.FEEDING_DUTY_CYCLE),
                m_feeder.setDutyCycle(FeederConstants.FEEDING_DUTY_CYCLE),
                m_verticalRoller.setDutyCycle(VerticalRollerConstants.OUTTAKE_DUTY_CYCLE),
                m_rollerFloor.setDutyCycle(-1))
            .withDeadline(Commands.waitSeconds(0.25))
            .andThen(
                Commands.sequence(
                        m_rollerFloor
                            .setVelocity(RollerFloorConstants.FEEDING_SPEED)
                            .withTimeout(1),
                        Commands.waitUntil(() -> isStuck()),
                        Commands.parallel(reverseRollerFloor()).withTimeout(0.1),
                        Commands.waitUntil(() -> isReversing()).withTimeout(1))
                    .repeatedly()));
  }

  /**
   * Gathers fuel in the hopper without feeding the shooter: the floor, belt and vertical roller run
   * while the feeder is stopped. After at least 0.5 s, once the roller floor slows below the
   * threshold (the hopper is packed), everything stops.
   *
   * @return command that ends only if interrupted, because the final stop() keeps running
   */
  public Command storeFuel() {
    return Commands.parallel(
            m_rollerFloor.setDutyCycle(RollerFloorConstants.STORING_DUTY_CYCLE),
            m_indexerBelt.setDutyCycle(IndexerBeltConstants.STORING_DUTY_CYCLE),
            m_verticalRoller.setDutyCycle(VerticalRollerConstants.STORING_DUTY_CYCLE),
            m_feeder.stop())
        .withDeadline(
            Commands.waitSeconds(0.5)
                .andThen(
                    Commands.waitUntil(
                        () -> m_rollerFloor.getVelocity().lt(STORE_STOPPED_SPEED_THRESHOLD))))
        .andThen(stop());
  }

  /**
   * Stops all indexer motors.
   *
   * @return command that runs until interrupted
   */
  public Command stop() {
    return Commands.parallel(
        m_rollerFloor.stop(), m_indexerBelt.stop(), m_feeder.stop(), m_verticalRoller.stop());
  }
}
