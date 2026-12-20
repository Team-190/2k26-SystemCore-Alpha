package edu.wpi.team190.gompeilib.robot.subsystems.vision.limelight;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.Mockito.*;

import edu.wpi.team190.gompeilib.GompeiLibTestBase;
import edu.wpi.team190.gompeilib.io.camera.monocular.limelight.LimelightModel;
import edu.wpi.team190.gompeilib.io.camera.monocular.limelight.MonocularCameraIOLimelight;
import org.junit.jupiter.api.Test;
import org.mockito.MockedConstruction;

public class LimelightCoprocessorHardwareTest extends GompeiLibTestBase {
  @Test
  public void testCreateBuildsCamerasOfTheGivenModel() {
    try (MockedConstruction<MonocularCameraIOLimelight> cameras =
        mockConstruction(
            MonocularCameraIOLimelight.class,
            (mock, context) ->
                assertEquals(LimelightModel.LIMELIGHT_3G, context.arguments().get(1)))) {
      LimelightCoprocessorHardware.create(LimelightModel.LIMELIGHT_3G)
          .cameras()
          .create(VisionCoprocessorHardwareLimelight4Test.CAMERA.camera);
      assertEquals(1, cameras.constructed().size());
    }
  }
}
