package edu.wpi.team190.gompeilib.io.camera.monocular.inputs;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.Test;

public class DetectionObservationTest {
  @Test
  public void testHoldsEachField() {
    DetectionObservation detection =
        new DetectionObservation(12, 3.5, 2, 0.87, -4.0, 1.5, 0.6, 9, TargetCorners.NONE);
    assertEquals(12, detection.frameIndex());
    assertEquals(3.5, detection.timestampSeconds());
    assertEquals(2, detection.classId());
    assertEquals(0.87, detection.confidence());
    assertEquals(-4.0, detection.txDegrees());
    assertEquals(1.5, detection.tyDegrees());
    assertEquals(0.6, detection.areaPercent());
    assertEquals(9, detection.trackId());
    assertEquals(TargetCorners.NONE, detection.corners());
  }

  @Test
  public void testComparesByValue() {
    assertEquals(
        new DetectionObservation(1, 2, 3, 0.5, 0, 0, 1, -1, TargetCorners.NONE),
        new DetectionObservation(1, 2, 3, 0.5, 0, 0, 1, -1, TargetCorners.NONE));
    assertNotEquals(
        new DetectionObservation(1, 2, 3, 0.5, 0, 0, 1, -1, TargetCorners.NONE),
        new DetectionObservation(1, 2, 4, 0.5, 0, 0, 1, -1, TargetCorners.NONE));
  }
}
