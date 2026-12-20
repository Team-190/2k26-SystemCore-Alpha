package edu.wpi.team190.gompeilib.io.camera.monocular.inputs;

import org.wpilib.math.geometry.Translation2d;

/**
 * A target's four corners in image pixels, in the order the device reports them. A record, not an
 * array, so it can be logged.
 *
 * @param corner0 the first corner
 * @param corner1 the second corner
 * @param corner2 the third corner
 * @param corner3 the fourth corner
 */
public record TargetCorners(
    Translation2d corner0, Translation2d corner1, Translation2d corner2, Translation2d corner3) {
  /** No corners reported */
  public static final TargetCorners NONE =
      new TargetCorners(
          Translation2d.ZERO, Translation2d.ZERO, Translation2d.ZERO, Translation2d.ZERO);

  /**
   * Creates corners from {@code [x, y]} pairs.
   *
   * @param corners the corners; anything but four pairs is {@link #NONE}
   * @return the corners
   */
  public static TargetCorners of(double[][] corners) {
    if (corners == null || corners.length != 4) {
      return NONE;
    }
    for (double[] corner : corners) {
      if (corner == null || corner.length < 2) {
        return NONE;
      }
    }
    return new TargetCorners(
        new Translation2d(corners[0][0], corners[0][1]),
        new Translation2d(corners[1][0], corners[1][1]),
        new Translation2d(corners[2][0], corners[2][1]),
        new Translation2d(corners[3][0], corners[3][1]));
  }
}
