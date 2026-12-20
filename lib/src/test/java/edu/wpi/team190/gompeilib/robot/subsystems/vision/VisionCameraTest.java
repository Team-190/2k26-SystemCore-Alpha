package edu.wpi.team190.gompeilib.robot.subsystems.vision;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.team190.gompeilib.GompeiLibTestBase;
import edu.wpi.team190.gompeilib.io.camera.monocular.config.CameraMount;
import edu.wpi.team190.gompeilib.io.camera.monocular.config.CameraPipeline;
import edu.wpi.team190.gompeilib.io.camera.monocular.config.MonocularCameraConfig;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.MonocularCameraObservations;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.PipelineType;
import edu.wpi.team190.gompeilib.io.camera.monocular.interfaces.MonocularCameraCapabilities;
import edu.wpi.team190.gompeilib.io.camera.monocular.interfaces.MonocularCameraIO;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose3d;

public class VisionCameraTest extends GompeiLibTestBase {
  @Test
  public void testBuildsItsCameraFromTheConfig() {
    VisionCameraConfig config =
        VisionCameraConfig.builder()
            .withCamera(
                MonocularCameraConfig.builder()
                    .withName("limelight-front")
                    .withMount(new CameraMount.Fixed(Pose3d.ZERO))
                    .withPipelines(
                        List.of(new CameraPipeline.Stored("tags", 0, PipelineType.FIDUCIAL)))
                    .build())
            .withStdDevs(new VisionStdDevs(1, 2, 3))
            .build();
    VisionCamera camera =
        new VisionCamera(
            config,
            MonocularCameraIO.replayFactory(
                (status, robotToCamera, pipelines) -> MonocularCameraObservations.EMPTY,
                MonocularCameraCapabilities.NONE));

    assertEquals("limelight-front", camera.getName());
    assertSame(config, camera.getConfig());
    assertSame(config.camera, camera.getCamera().getConfig());
  }
}
