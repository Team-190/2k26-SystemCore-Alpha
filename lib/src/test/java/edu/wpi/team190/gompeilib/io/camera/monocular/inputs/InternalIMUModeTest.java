package edu.wpi.team190.gompeilib.io.camera.monocular.inputs;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.team190.gompeilib.io.camera.monocular.limelight.LimelightConversions;
import org.junit.jupiter.api.Test;

public class InternalIMUModeTest {
  @Test
  public void testTelemetryDefaultsToUnknown() {
    assertEquals(InternalIMUMode.UNKNOWN, new MonocularCameraIMUAutoLogged().imuMode);
  }

  @Test
  public void testEveryModeRoundTripsThroughLimelight() {
    for (InternalIMUMode mode : InternalIMUMode.values()) {
      assertEquals(
          mode,
          LimelightConversions.toInternalIMUMode(LimelightConversions.toLimelightIMUMode(mode)));
    }
  }
}
