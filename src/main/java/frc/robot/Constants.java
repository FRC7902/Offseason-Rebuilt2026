package frc.robot;

/** Robot-wide constants for driver input. Mechanism constants live next to their subsystems. */
public class Constants {
  public static final int DRIVER_CONTROLLER_PORT = 0; // USB port in the Driver Station
  public static final double DRIVER_CONTROLLER_DEADBAND =
      0.05; // stick values below this count as 0
  // How far (0 to 1) L2 / R2 must be pulled to count as pressed.
  public static final double DRIVER_CONTROLLER_TRIGGER_THRESHOLD = 0.5;
}
