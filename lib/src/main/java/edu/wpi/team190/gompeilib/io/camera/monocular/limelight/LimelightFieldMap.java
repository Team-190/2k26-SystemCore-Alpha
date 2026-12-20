package edu.wpi.team190.gompeilib.io.camera.monocular.limelight;

import com.limelightvision.FieldMap;
import com.limelightvision.Limelight;

/**
 * The field map every Limelight on the robot localizes against, deployed from the robot in place of
 * the map uploaded to each camera. Useful for practice fields whose tags differ from the official
 * layout. Each camera reports whether it took the map in {@code sharedFieldMapState}.
 */
public final class LimelightFieldMap {
  private LimelightFieldMap() {}

  /**
   * Sends a field map from the robot's deploy directory to every Limelight.
   *
   * @param deployPath a {@code .fmap} file, relative to the robot's deploy directory
   * @throws IllegalArgumentException if the file is empty or larger than {@link
   *     Limelight#MAX_SHARED_MAP_BYTES}
   * @throws java.io.UncheckedIOException if the file cannot be read
   */
  public static void publish(String deployPath) {
    Limelight.setSharedMap(FieldMap.fromDeployDirectory(deployPath));
  }

  /** Returns every Limelight to the field map uploaded to it. */
  public static void clear() {
    Limelight.clearSharedMap();
  }
}
