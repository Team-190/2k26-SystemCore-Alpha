package edu.wpi.team190.gompeilib.io.camera.monocular;

import edu.wpi.team190.gompeilib.io.camera.monocular.config.CameraMount;
import edu.wpi.team190.gompeilib.io.camera.monocular.config.CameraPipeline;
import edu.wpi.team190.gompeilib.io.camera.monocular.config.MonocularCameraConfig;
import edu.wpi.team190.gompeilib.io.camera.monocular.interfaces.MonocularCameraIO;
import java.util.List;
import java.util.function.DoubleSupplier;

/** Builds cameras around test IOs */
final class Cameras {
  private Cameras() {}

  static MonocularCameraConfig config(CameraMount mount, List<CameraPipeline> pipelines) {
    return MonocularCameraConfig.builder()
        .withName("test")
        .withMount(mount)
        .withPipelines(pipelines)
        .build();
  }

  static MonocularCamera create(
      MonocularCameraIO io,
      CameraMount mount,
      List<CameraPipeline> pipelines,
      DoubleSupplier clockSeconds) {
    return new MonocularCamera(config(mount, pipelines), io, clockSeconds);
  }

  static MonocularCamera create(
      MonocularCameraIO io, CameraMount mount, List<CameraPipeline> pipelines) {
    return create(io, mount, pipelines, () -> 0.0);
  }
}
