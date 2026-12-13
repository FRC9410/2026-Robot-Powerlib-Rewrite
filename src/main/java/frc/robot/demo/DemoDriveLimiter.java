package frc.robot.demo;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.filter.SlewRateLimiter;

// Caps drive speed in demo mode and smooths changes so the robot can't lurch
public final class DemoDriveLimiter {
  private final SlewRateLimiter xLimiter =
      new SlewRateLimiter(DemoConstants.TRANSLATION_SLEW_METERS_PER_SECOND_SQUARED);
  private final SlewRateLimiter yLimiter =
      new SlewRateLimiter(DemoConstants.TRANSLATION_SLEW_METERS_PER_SECOND_SQUARED);
  private final SlewRateLimiter omegaLimiter =
      new SlewRateLimiter(DemoConstants.ROTATION_SLEW_RADIANS_PER_SECOND_SQUARED);

  // Returns {vx, vy, omega}. Translation is capped as a vector so diagonals aren't faster.
  public double[] limit(double vx, double vy, double omega) {
    double speed = Math.hypot(vx, vy);
    double max = DemoConstants.MAX_SPEED_METERS_PER_SECOND;
    if (speed > max) {
      vx *= max / speed;
      vy *= max / speed;
    }
    double maxOmega = DemoConstants.MAX_ROTATION_RADIANS_PER_SECOND;
    omega = MathUtil.clamp(omega, -maxOmega, maxOmega);
    return new double[] {xLimiter.calculate(vx), yLimiter.calculate(vy), omegaLimiter.calculate(omega)};
  }

  // Start from a standstill next time (after a stop or disable)
  public void reset() {
    xLimiter.reset(0);
    yLimiter.reset(0);
    omegaLimiter.reset(0);
  }
}
