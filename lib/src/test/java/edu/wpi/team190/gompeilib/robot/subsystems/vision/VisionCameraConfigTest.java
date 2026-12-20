package edu.wpi.team190.gompeilib.robot.subsystems.vision;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.Test;

public class VisionCameraConfigTest {
  @Test
  public void testCameraAndStdDevsAreRequired() {
    assertThrows(
        NullPointerException.class,
        () -> VisionCameraConfig.builder().withStdDevs(new VisionStdDevs(1, 2, 3)).build());
    assertThrows(NullPointerException.class, () -> VisionCameraConfig.builder().build());
  }
}
