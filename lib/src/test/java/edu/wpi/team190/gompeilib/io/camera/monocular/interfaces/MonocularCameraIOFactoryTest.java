package edu.wpi.team190.gompeilib.io.camera.monocular.interfaces;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.team190.gompeilib.io.camera.monocular.config.CameraMount;
import edu.wpi.team190.gompeilib.io.camera.monocular.config.CameraPipeline;
import edu.wpi.team190.gompeilib.io.camera.monocular.config.MonocularCameraConfig;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.MonocularCameraObservations;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.PipelineType;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose3d;

public class MonocularCameraIOFactoryTest {
  @Test
  public void testFactoriesAreGivenTheCamerasConfig() {
    MonocularCameraConfig config =
        MonocularCameraConfig.builder()
            .withName("limelight-left")
            .withMount(new CameraMount.Fixed(Pose3d.ZERO))
            .withPipelines(List.of(new CameraPipeline.Stored("tags", 0, PipelineType.FIDUCIAL)))
            .build();
    MonocularCameraConfig[] received = new MonocularCameraConfig[1];
    MonocularCameraIOFactory factory =
        c -> {
          received[0] = c;
          return MonocularCameraIO.replay(
              (status, pose, pipelines) -> MonocularCameraObservations.EMPTY,
              MonocularCameraCapabilities.NONE);
        };

    assertNotNull(factory.create(config));
    assertSame(config, received[0]);
  }
}
