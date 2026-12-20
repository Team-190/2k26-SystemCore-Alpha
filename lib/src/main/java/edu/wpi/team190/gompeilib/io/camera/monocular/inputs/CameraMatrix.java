package edu.wpi.team190.gompeilib.io.camera.monocular.inputs;

import org.wpilib.math.linalg.MatBuilder;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N3;
import org.wpilib.math.util.Nat;

/**
 * A pinhole camera matrix {@code [[fx, skew, cx], [0, fy, cy], [0, 0, 1]]}, in pixels.
 *
 * @param fx horizontal focal length
 * @param fy vertical focal length
 * @param cx horizontal principal point
 * @param cy vertical principal point
 * @param skew axis skew, usually 0
 */
public record CameraMatrix(double fx, double fy, double cx, double cy, double skew) {
  /** A matrix a device has not reported; every entry is 0 */
  public static final CameraMatrix UNREPORTED = new CameraMatrix(0, 0, 0, 0, 0);

  /**
   * Creates a camera matrix from its row-major entries.
   *
   * @param rowMajor {@code [fx, skew, cx, 0, fy, cy, 0, 0, 1]}
   * @return the camera matrix
   * @throws IllegalArgumentException if {@code rowMajor} is not 9 long or is not a camera matrix
   */
  public static CameraMatrix fromRowMajor(double[] rowMajor) {
    if (rowMajor.length != 9) {
      throw new IllegalArgumentException("A camera matrix has 9 entries, got " + rowMajor.length);
    }
    if (rowMajor[3] != 0 || rowMajor[6] != 0 || rowMajor[7] != 0 || rowMajor[8] != 1) {
      throw new IllegalArgumentException(
          "A camera matrix's lower rows must be [0, fy, cy] and [0, 0, 1]");
    }
    return new CameraMatrix(rowMajor[0], rowMajor[4], rowMajor[2], rowMajor[5], rowMajor[1]);
  }

  /**
   * Gets the row-major entries.
   *
   * @return {@code [fx, skew, cx, 0, fy, cy, 0, 0, 1]}
   */
  public double[] toRowMajor() {
    return new double[] {fx, skew, cx, 0, fy, cy, 0, 0, 1};
  }

  /**
   * Gets the camera matrix.
   *
   * @return the 3x3 matrix
   */
  public Matrix<N3, N3> toMatrix() {
    return MatBuilder.fill(Nat.N3(), Nat.N3(), toRowMajor());
  }
}
