package edu.wpi.team190.gompeilib.robot.subsystems.vision.limelight;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.Mockito.*;

import edu.wpi.team190.gompeilib.GompeiLibTestBase;
import edu.wpi.team190.gompeilib.io.camera.coprocessor.config.CoprocessorConfig;
import edu.wpi.team190.gompeilib.io.camera.coprocessor.limelight.CoprocessorIOLimelight;
import edu.wpi.team190.gompeilib.io.camera.coprocessor.sim.CoprocessorIOSim;
import edu.wpi.team190.gompeilib.io.camera.monocular.config.CameraMount;
import edu.wpi.team190.gompeilib.io.camera.monocular.config.CameraPipeline;
import edu.wpi.team190.gompeilib.io.camera.monocular.config.MonocularCameraConfig;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.PipelineType;
import edu.wpi.team190.gompeilib.io.camera.monocular.limelight.MonocularCameraIOLimelight;
import edu.wpi.team190.gompeilib.robot.subsystems.vision.VisionCameraConfig;
import edu.wpi.team190.gompeilib.robot.subsystems.vision.VisionCoprocessorConfig;
import edu.wpi.team190.gompeilib.robot.subsystems.vision.VisionCoprocessorHardware;
import edu.wpi.team190.gompeilib.robot.subsystems.vision.VisionStdDevs;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.mockito.MockedConstruction;
import org.wpilib.math.geometry.Pose3d;

public class VisionCoprocessorHardwareLimelight4Test extends GompeiLibTestBase {
  static final VisionCameraConfig CAMERA =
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

  @Test
  public void testCreateBuildsBothHalvesOfALimelight() {
    VisionCoprocessorConfig config = VisionCoprocessorConfigLimelight.of(CAMERA);
    try (MockedConstruction<CoprocessorIOLimelight> coprocessors =
            mockConstruction(CoprocessorIOLimelight.class);
        MockedConstruction<MonocularCameraIOLimelight> cameras =
            mockConstruction(MonocularCameraIOLimelight.class)) {
      VisionCoprocessorHardware hardware = VisionCoprocessorHardwareLimelight4.create();

      assertSame(
          hardware.coprocessor().create(config.coprocessor), coprocessors.constructed().get(0));
      hardware.cameras().create(CAMERA.camera);
      assertEquals(1, cameras.constructed().size());
    }
  }

  @Test
  public void testReplayBuildsNoLimelight() {
    try (MockedConstruction<CoprocessorIOLimelight> coprocessors =
            mockConstruction(CoprocessorIOLimelight.class);
        MockedConstruction<MonocularCameraIOLimelight> cameras =
            mockConstruction(MonocularCameraIOLimelight.class)) {
      VisionCoprocessorHardware hardware = VisionCoprocessorHardwareLimelight4.replay();
      hardware.coprocessor().create(CoprocessorConfig.builder().withName("x").build());
      hardware.cameras().create(CAMERA.camera);

      assertTrue(coprocessors.constructed().isEmpty());
      assertTrue(cameras.constructed().isEmpty());
    }
  }

  @Test
  public void testSimCoprocessorIsConnected() {
    VisionCoprocessorHardware hardware =
        VisionCoprocessorHardwareLimelight4.sim(null, () -> Pose3d.ZERO);
    assertInstanceOf(
        CoprocessorIOSim.class,
        hardware.coprocessor().create(CoprocessorConfig.builder().withName("x").build()));
  }
}
