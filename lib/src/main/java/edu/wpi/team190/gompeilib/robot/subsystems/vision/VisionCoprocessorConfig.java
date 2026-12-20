package edu.wpi.team190.gompeilib.robot.subsystems.vision;

import edu.wpi.team190.gompeilib.io.camera.coprocessor.config.CoprocessorConfig;
import java.util.List;
import lombok.Builder;
import lombok.NonNull;

/**
 * One coprocessor {@link Vision} localizes with, and the cameras it runs. A Limelight is one
 * coprocessor running one camera under the same name; SystemCore is one coprocessor running up to
 * four USB cameras.
 */
@Builder(setterPrefix = "with", toBuilder = true)
public class VisionCoprocessorConfig {
  /** The coprocessor. */
  @NonNull public final CoprocessorConfig coprocessor;

  /** The cameras the coprocessor runs, at least one, with distinct names. */
  @NonNull public final List<VisionCameraConfig> cameras;
}
