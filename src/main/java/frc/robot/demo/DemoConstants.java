package frc.robot.demo;

// Demo mode: driving from the phone driver station at public demos.
// When DEMO_MODE is false none of the demo code runs and the robot works as normal.
public final class DemoConstants {
  private DemoConstants() {}

  // true only for demos. With it on, the robot only moves while the phone's heartbeat arrives,
  // so a regular driver station can't drive it. Set it false before this reaches main: the sim
  // tests drive and run autos with no phone and fail while it's on.
  public static final boolean DEMO_MODE = true;

  // The phone sends a counter on joystick 1, axis 0 that changes every packet
  public static final int HEARTBEAT_PORT = 1;
  public static final int HEARTBEAT_AXIS = 0;
  public static final double HEARTBEAT_TIMEOUT_SECONDS = 0.5;
  // Pressed on joystick 1 when the phone is driving with a real controller. Then the speed cap is
  // skipped; touch driving (or no signal) stays capped.
  public static final int CONTROLLER_MODE_BUTTON = 1;

  // Speed cap for touch driving. Start low and tune after testing.
  public static final double MAX_SPEED_METERS_PER_SECOND = 1.0;
  public static final double MAX_ROTATION_RADIANS_PER_SECOND = 1.5;
  // How fast speed can change, so the robot can't lurch
  public static final double TRANSLATION_SLEW_METERS_PER_SECOND_SQUARED = 2.0;
  public static final double ROTATION_SLEW_RADIANS_PER_SECOND_SQUARED = 3.0;

  // Set true to keep a mechanism off in demo mode. Unlocked ones still need a live phone
  // heartbeat and stop with everything else when the guard trips.
  public static final boolean INTAKE_LOCKED = false;
  public static final boolean EJECT_LOCKED = false;
  public static final boolean SHOOTER_LOCKED = false;
}
