package edu.wpi.team190.gompeilib.io.camera.monocular.interfaces;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.Test;

public class MonocularCameraCapabilitiesTest {
  @Test
  public void testNoneHasNoCapability() {
    MonocularCameraCapabilities none = MonocularCameraCapabilities.NONE;
    assertFalse(none.deployedPipelines());
    assertFalse(none.internalIMU());
    assertFalse(none.rewind());
    assertFalse(none.throttle());
  }

  @Test
  public void testComparesByValue() {
    assertEquals(
        new MonocularCameraCapabilities(true, false, true, false),
        new MonocularCameraCapabilities(true, false, true, false));
    assertNotEquals(
        MonocularCameraCapabilities.NONE,
        new MonocularCameraCapabilities(false, false, false, true));
  }
}
