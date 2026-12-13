package frc.robot.demo;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

class DemoGuardTest {
  private double now = 0.0;
  private double heartbeat = 0.0;
  private boolean enabled = false;
  private boolean controllerMode = false;
  private int stops = 0;
  private final DemoGuard guard =
      new DemoGuard(() -> now, () -> heartbeat, () -> enabled, () -> controllerMode, () -> stops++);

  // One 20 ms robot loop. beating = the phone changed the heartbeat this loop.
  private void loop(boolean beating) {
    now += 0.02;
    if (beating) heartbeat = heartbeat >= 1.0 ? -1.0 : heartbeat + 0.01;
    guard.update();
  }

  private void loops(double seconds, boolean beating) {
    for (int i = 0; i < Math.round(seconds / 0.02); i++) loop(beating);
  }

  private void enableWithHeartbeat() {
    loops(0.1, true);
    enabled = true;
    loop(true);
  }

  @Test
  void liveHeartbeatAllowsMotion() {
    enableWithHeartbeat();
    loops(5.0, true);
    assertTrue(guard.heartbeatAllowsMotion());
    assertEquals(0, stops);
  }

  @Test
  void neverAllowedWhileDisabled() {
    loops(1.0, true);
    assertFalse(guard.heartbeatAllowsMotion());
  }

  @Test
  void noHeartbeatEverMeansNoMotion() {
    enabled = true;
    loops(1.0, false);
    assertFalse(guard.heartbeatAllowsMotion());
    assertTrue(guard.isTripped());
  }

  @Test
  void stillAllowedAt049Seconds() {
    enableWithHeartbeat();
    loops(0.48, false);
    assertTrue(guard.heartbeatAllowsMotion());
    assertEquals(0, stops);
  }

  @Test
  void trippedAt051Seconds() {
    enableWithHeartbeat();
    loops(0.52, false);
    assertFalse(guard.heartbeatAllowsMotion());
    assertTrue(guard.isTripped());
    assertEquals(1, stops);
  }

  @Test
  void stopsOnlyOncePerTrip() {
    enableWithHeartbeat();
    loops(3.0, false);
    assertEquals(1, stops);
  }

  @Test
  void staysTrippedWhenHeartbeatReturns() {
    enableWithHeartbeat();
    loops(0.6, false);
    loops(2.0, true);
    assertFalse(guard.heartbeatAllowsMotion());
    assertTrue(guard.isTripped());
  }

  @Test
  void disableAndEnableClearsTheTrip() {
    enableWithHeartbeat();
    loops(0.6, false);
    enabled = false;
    loop(true);
    assertFalse(guard.isTripped());
    enabled = true;
    loop(true);
    assertTrue(guard.heartbeatAllowsMotion());
  }

  @Test
  void reEnableWithoutHeartbeatTripsAgain() {
    enableWithHeartbeat();
    loops(0.6, false);
    enabled = false;
    loop(false);
    enabled = true;
    loop(false);
    assertFalse(guard.heartbeatAllowsMotion());
    assertEquals(2, stops);
  }

  @Test
  void frozenNonZeroHeartbeatStillTrips() {
    heartbeat = 0.37;
    enableWithHeartbeat();
    loops(0.6, false);
    assertFalse(guard.heartbeatAllowsMotion());
  }

  @Test
  void demoModeOffAlwaysAllowsMotion() {
    // This project ships with DEMO_MODE off, so a regular driver station drives as normal
    if (DemoConstants.DEMO_MODE) return;
    enabled = true;
    loops(2.0, false);
    assertTrue(guard.motionAllowed());
  }

  @Test
  void touchIsCappedControllerIsNot() {
    if (!DemoConstants.DEMO_MODE) {
      assertFalse(guard.speedCapped());
      return;
    }
    controllerMode = false;
    assertTrue(guard.speedCapped());
    controllerMode = true;
    assertFalse(guard.speedCapped());
  }

  @Test
  void controllerModeStillNeedsTheHeartbeat() {
    controllerMode = true;
    enableWithHeartbeat();
    loops(0.6, false);
    assertFalse(guard.heartbeatAllowsMotion());
    assertTrue(guard.isTripped());
  }
}
