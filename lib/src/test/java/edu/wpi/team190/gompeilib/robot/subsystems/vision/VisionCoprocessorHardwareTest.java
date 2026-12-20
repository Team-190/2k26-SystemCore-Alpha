package edu.wpi.team190.gompeilib.robot.subsystems.vision;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.team190.gompeilib.io.camera.coprocessor.interfaces.CoprocessorIO;
import org.junit.jupiter.api.Test;

public class VisionCoprocessorHardwareTest {
  @Test
  public void testRejectsMissingComponents() {
    assertThrows(
        NullPointerException.class, () -> new VisionCoprocessorHardware(null, config -> null));
    assertThrows(
        NullPointerException.class,
        () -> new VisionCoprocessorHardware(CoprocessorIO.REPLAY_FACTORY, null));
  }
}
