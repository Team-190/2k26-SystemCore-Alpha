package edu.wpi.team190.gompeilib.io.camera.monocular.limelight;

import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.Millimeters;

import com.limelightvision.FieldMap;
import com.limelightvision.Limelight;
import java.util.Locale;
import org.wpilib.fields.Field;
import org.wpilib.fields.FieldTag;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N3;
import org.wpilib.units.measure.Distance;

/**
 * The field map every Limelight on the robot localizes against, deployed from the robot in place of
 * the map uploaded to each camera. Useful for practice fields whose tags differ from the official
 * layout. Each camera reports whether it took the map in {@code sharedFieldMapState}.
 */
public final class LimelightFieldMap {
  /** The edge length of an FRC AprilTag's black border: 6.5 in. */
  public static final Distance FRC_TAG_SIZE = Inches.of(6.5);

  /** The tag family FRC uses, in Limelight's name for it. */
  static final String FRC_TAG_FAMILY = "apriltag3_36h11_classic";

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

  /**
   * Builds a Limelight field map of a WPILib field's tags, all FRC-sized. Used to simulate
   * Limelights on any field WPILib knows.
   *
   * @param field the field
   * @return the field map
   */
  public static FieldMap fromField(Field field) {
    return fromField(field, FRC_TAG_SIZE);
  }

  /**
   * Builds a Limelight field map of a WPILib field's tags, all one size. Limelight field maps place
   * tags relative to the field's center; WPILib places them relative to the field's origin, which
   * is blue-origin unless the field was moved.
   *
   * @param field the field
   * @param tagSize the edge length of each tag's black border
   * @return the field map
   */
  public static FieldMap fromField(Field field, Distance tagSize) {
    double halfLength = field.getFieldLength() / 2.0;
    double halfWidth = field.getFieldWidth() / 2.0;
    StringBuilder json = new StringBuilder();
    json.append("{\"fieldlength\":")
        .append(number(field.getFieldLength()))
        .append(",\"fieldwidth\":")
        .append(number(field.getFieldWidth()))
        .append(",\"fiducials\":[");
    boolean first = true;
    for (FieldTag tag : field.getTags()) {
      Pose3d pose = field.getTagPose(tag.getID()).orElse(tag.getPose());
      Matrix<N3, N3> rotation = pose.getRotation().toMatrix();
      double[] translation = {pose.getX() - halfLength, pose.getY() - halfWidth, pose.getZ()};
      if (!first) {
        json.append(',');
      }
      first = false;
      json.append("{\"id\":")
          .append(tag.getID())
          .append(",\"family\":\"")
          .append(FRC_TAG_FAMILY)
          .append("\",\"size\":")
          .append(number(tagSize.in(Millimeters)))
          .append(",\"transform\":[");
      // Row-major 4x4: rotation and translation, then the homogeneous row
      for (int row = 0; row < 3; row++) {
        for (int col = 0; col < 3; col++) {
          json.append(number(rotation.get(row, col))).append(',');
        }
        json.append(number(translation[row])).append(',');
      }
      json.append("0,0,0,1]}");
    }
    json.append("]}");
    return FieldMap.fromString(json.toString());
  }

  private static String number(double value) {
    return String.format(Locale.ROOT, "%.9f", value);
  }
}
