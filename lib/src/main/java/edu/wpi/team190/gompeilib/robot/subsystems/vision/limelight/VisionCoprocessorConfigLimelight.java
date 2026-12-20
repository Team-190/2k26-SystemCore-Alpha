package edu.wpi.team190.gompeilib.robot.subsystems.vision.limelight;

import edu.wpi.team190.gompeilib.io.camera.coprocessor.config.CoprocessorConfig;
import edu.wpi.team190.gompeilib.robot.subsystems.vision.VisionCameraConfig;
import edu.wpi.team190.gompeilib.robot.subsystems.vision.VisionCoprocessorConfig;
import java.util.List;

/** Configures a standalone Limelight: one coprocessor running one camera under the same name. */
public final class VisionCoprocessorConfigLimelight {
  private VisionCoprocessorConfigLimelight() {}

  /**
   * Configures a Limelight from its camera. A Limelight's camera and coprocessor share its
   * NetworkTables name, so the coprocessor takes the camera's.
   *
   * @param camera the camera
   * @return the config
   */
  public static VisionCoprocessorConfig of(VisionCameraConfig camera) {
    return VisionCoprocessorConfig.builder()
        .withCoprocessor(CoprocessorConfig.builder().withName(camera.camera.name).build())
        .withCameras(List.of(camera))
        .build();
  }
}
