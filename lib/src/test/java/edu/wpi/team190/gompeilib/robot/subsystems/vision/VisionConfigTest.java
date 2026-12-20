package edu.wpi.team190.gompeilib.robot.subsystems.vision;

import static org.junit.jupiter.api.Assertions.*;
import static org.wpilib.units.Units.*;

import org.junit.jupiter.api.Test;

public class VisionConfigTest {
  @Test
  public void testDefaultsMatchTheOldVisionConstants() {
    VisionConfig config = VisionConfig.DEFAULT;
    assertEquals(0.4, config.ambiguityThreshold);
    assertEquals(10.0, config.maxTagDistance.in(Meters), 1e-9);
    assertEquals(0.5, config.fieldBorderMargin.in(Meters), 1e-9);
    assertEquals(720.0, config.maxHeadingConstrainedYawRate.in(DegreesPerSecond), 1e-9);
    assertEquals(0.15, config.thetaGateMaxVelocity.in(MetersPerSecond), 1e-9);
    assertEquals(0.05, config.thetaGateMaxAngularVelocity.in(RadiansPerSecond), 1e-9);
    assertEquals(1.2, config.stdDevDistanceExponent);
    assertEquals(2.0, config.stdDevTagCountExponent);
  }

  @Test
  public void testNullMeasuresAreRejected() {
    assertThrows(
        NullPointerException.class, () -> VisionConfig.builder().withMaxTagDistance(null).build());
  }
}
