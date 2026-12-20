package edu.wpi.team190.gompeilib.io.camera.monocular.limelight;

import static org.junit.jupiter.api.Assertions.*;

import com.limelightvision.sim.LimelightHardware;
import org.junit.jupiter.api.Test;

public class LimelightModelTest {
  @Test
  public void testOnlyTheLimelight4HasAnIMUAndRewind() {
    for (LimelightModel model : LimelightModel.values()) {
      boolean ll4 = model == LimelightModel.LIMELIGHT_4;
      assertEquals(ll4, model.hasInternalIMU(), model.name());
      assertEquals(ll4, model.hasRewind(), model.name());
    }
  }

  @Test
  public void testOnlyThe2PlusAnd3HaveLEDs() {
    for (LimelightModel model : LimelightModel.values()) {
      boolean leds =
          model == LimelightModel.LIMELIGHT_2_PLUS || model == LimelightModel.LIMELIGHT_3;
      assertEquals(leds, model.hasLEDs(), model.name());
    }
  }

  @Test
  public void testSimHardwareMatchesTheModel() {
    assertEquals(
        LimelightHardware.LIMELIGHT_4,
        LimelightModel.LIMELIGHT_4.defaultSimHardware().orElseThrow());
    assertTrue(LimelightModel.SYSTEMCORE_USB.defaultSimHardware().isEmpty());
    for (LimelightModel model : LimelightModel.values()) {
      model
          .defaultSimHardware()
          .ifPresent(
              hardware -> assertEquals(model.hasInternalIMU(), hardware.hasIMU(), model.name()));
    }
  }
}
