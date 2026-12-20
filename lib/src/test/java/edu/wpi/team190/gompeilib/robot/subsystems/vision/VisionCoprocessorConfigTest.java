package edu.wpi.team190.gompeilib.robot.subsystems.vision;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.team190.gompeilib.io.camera.coprocessor.config.CoprocessorConfig;
import java.util.List;
import org.junit.jupiter.api.Test;

public class VisionCoprocessorConfigTest {
  @Test
  public void testCoprocessorAndCamerasAreRequired() {
    assertThrows(
        NullPointerException.class,
        () -> VisionCoprocessorConfig.builder().withCameras(List.of()).build());
    assertThrows(
        NullPointerException.class,
        () ->
            VisionCoprocessorConfig.builder()
                .withCoprocessor(CoprocessorConfig.builder().withName("x").build())
                .build());
  }
}
