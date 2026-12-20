package edu.wpi.team190.gompeilib.io.camera.monocular.outputs;

import static org.junit.jupiter.api.Assertions.*;

import com.limelightvision.LEDMode;
import edu.wpi.team190.gompeilib.io.camera.monocular.limelight.LimelightConversions;
import org.junit.jupiter.api.Test;

public class CameraLEDModeTest {
  @Test
  public void testEachModeMapsToLimelight() {
    assertEquals(
        LEDMode.PIPELINE_CONTROL,
        LimelightConversions.toLimelightLEDMode(CameraLEDMode.PIPELINE_CONTROL));
    assertEquals(LEDMode.FORCE_OFF, LimelightConversions.toLimelightLEDMode(CameraLEDMode.OFF));
    assertEquals(LEDMode.FORCE_BLINK, LimelightConversions.toLimelightLEDMode(CameraLEDMode.BLINK));
    assertEquals(LEDMode.FORCE_ON, LimelightConversions.toLimelightLEDMode(CameraLEDMode.ON));
  }
}
