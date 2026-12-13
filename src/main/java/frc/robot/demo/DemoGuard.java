package frc.robot.demo;

import edu.wpi.first.wpilibj.DataLogManager;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

// Second safety layer for demo mode, separate from the phone app's own SafetyController.
// Motors may move only while the phone's heartbeat keeps changing. If it stops for 0.5 s while
// enabled, the guard trips: everything stops and stays stopped until the robot is disabled and
// enabled again with a live heartbeat.
public final class DemoGuard {
  private final DoubleSupplier clockSeconds;
  private final DoubleSupplier heartbeat;
  private final BooleanSupplier enabled;
  private final BooleanSupplier controllerMode;
  private final Runnable stopEverything;

  private double lastValue = Double.NaN;
  private double lastChange = Double.NEGATIVE_INFINITY;
  private boolean tripped = false;
  private boolean allowed = false;

  // Real robot: reads the driver station. stopEverything runs once when the guard trips.
  public DemoGuard(Runnable stopEverything) {
    this(Timer::getFPGATimestamp, DemoGuard::readHeartbeat, DriverStation::isEnabled,
        DemoGuard::readControllerMode, stopEverything);
  }

  // For tests: fake clock, heartbeat, enabled state and controller mode
  public DemoGuard(DoubleSupplier clockSeconds, DoubleSupplier heartbeat, BooleanSupplier enabled,
      BooleanSupplier controllerMode, Runnable stopEverything) {
    this.clockSeconds = clockSeconds;
    this.heartbeat = heartbeat;
    this.enabled = enabled;
    this.controllerMode = controllerMode;
    this.stopEverything = stopEverything;
  }

  // Call once per robot loop, before the command scheduler runs
  public void update() {
    double now = clockSeconds.getAsDouble();
    double value = heartbeat.getAsDouble();
    // The first reading isn't a change, so a robot that never got a heartbeat never counts as alive
    if (!Double.isNaN(lastValue) && value != lastValue) {
      lastChange = now;
    }
    lastValue = value;
    boolean alive = now - lastChange < DemoConstants.HEARTBEAT_TIMEOUT_SECONDS;

    if (!enabled.getAsBoolean()) {
      tripped = false;
      allowed = false;
      return;
    }
    if (!alive && !tripped) {
      tripped = true;
      stopEverything.run();
      DataLogManager.log("DemoGuard: phone heartbeat lost, motors stopped");
    }
    allowed = alive && !tripped;
  }

  // True when motors may move. Always true when demo mode is off.
  public boolean motionAllowed() {
    return !DemoConstants.DEMO_MODE || heartbeatAllowsMotion();
  }

  // The guard's own answer, whether or not demo mode is on
  public boolean heartbeatAllowsMotion() {
    return allowed;
  }

  // Demo mode caps speed for touch driving. A real controller on the phone drives at normal speed.
  public boolean speedCapped() {
    return DemoConstants.DEMO_MODE && !controllerMode.getAsBoolean();
  }

  public boolean isTripped() {
    return tripped;
  }

  // Missing button = touch, so an unknown phone stays capped
  private static boolean readControllerMode() {
    if (DriverStation.getStickButtonCount(DemoConstants.HEARTBEAT_PORT) < DemoConstants.CONTROLLER_MODE_BUTTON) {
      return false;
    }
    return DriverStation.getStickButton(DemoConstants.HEARTBEAT_PORT, DemoConstants.CONTROLLER_MODE_BUTTON);
  }

  // Avoids the "axis not available" warning spam when no phone is connected
  private static double readHeartbeat() {
    if (DriverStation.getStickAxisCount(DemoConstants.HEARTBEAT_PORT) <= DemoConstants.HEARTBEAT_AXIS) {
      return 0.0;
    }
    return DriverStation.getStickAxis(DemoConstants.HEARTBEAT_PORT, DemoConstants.HEARTBEAT_AXIS);
  }
}
