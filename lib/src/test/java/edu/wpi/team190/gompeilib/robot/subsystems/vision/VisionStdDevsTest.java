package edu.wpi.team190.gompeilib.robot.subsystems.vision;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.Test;

public class VisionStdDevsTest {
  @Test
  public void testHoldsEachCoefficient() {
    VisionStdDevs stdDevs = new VisionStdDevs(0.05, 10.0, 0.02);
    assertEquals(0.05, stdDevs.multiTagXY());
    assertEquals(10.0, stdDevs.multiTagTheta());
    assertEquals(0.02, stdDevs.headingConstrainedXY());
  }
}
