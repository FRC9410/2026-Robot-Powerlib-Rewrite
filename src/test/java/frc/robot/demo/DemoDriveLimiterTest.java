package frc.robot.demo;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

class DemoDriveLimiterTest {
  private DemoDriveLimiter limiter;

  @BeforeEach
  void setUp() {
    assertTrue(HAL.initialize(500, 0));
    SimHooks.pauseTiming();
    limiter = new DemoDriveLimiter();
  }

  @AfterEach
  void tearDown() {
    SimHooks.resumeTiming();
  }

  // Runs the limiter for `seconds` of 20 ms loops with the same input; returns the last output
  private double[] hold(double vx, double vy, double omega, double seconds) {
    double[] out = null;
    for (int i = 0; i < Math.round(seconds / 0.02); i++) {
      SimHooks.stepTiming(0.02);
      out = limiter.limit(vx, vy, omega);
    }
    return out;
  }

  @Test
  void fullStickIsCapped() {
    double[] out = hold(5.0, 0.0, 10.0, 3.0);
    assertEquals(DemoConstants.MAX_SPEED_METERS_PER_SECOND, out[0], 1e-6);
    assertEquals(DemoConstants.MAX_ROTATION_RADIANS_PER_SECOND, out[2], 1e-6);
  }

  @Test
  void diagonalIsNotFaster() {
    double[] out = hold(5.0, 5.0, 0.0, 3.0);
    assertEquals(DemoConstants.MAX_SPEED_METERS_PER_SECOND, Math.hypot(out[0], out[1]), 1e-6);
  }

  @Test
  void cannotLurch() {
    // One loop after a full-stick command, speed has only grown by one slew step
    double[] out = hold(5.0, 0.0, 0.0, 0.02);
    assertTrue(out[0] <= DemoConstants.TRANSLATION_SLEW_METERS_PER_SECOND_SQUARED * 0.02 + 1e-6);
  }

  @Test
  void slowInputPassesThrough() {
    double[] out = hold(0.3, -0.2, 0.5, 3.0);
    assertEquals(0.3, out[0], 1e-6);
    assertEquals(-0.2, out[1], 1e-6);
    assertEquals(0.5, out[2], 1e-6);
  }
}
