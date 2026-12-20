package edu.wpi.team190.gompeilib.io.camera.monocular.inputs;

import java.util.Arrays;
import org.wpilib.math.linalg.MatBuilder;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N14;
import org.wpilib.math.util.Nat;

/**
 * OpenCV pinhole lens distortion ({@link LensModel#OPENCV}): radial {@code k1..k6}, tangential
 * {@code p1, p2}, thin prism {@code s1..s4} and tilt {@code tauX, tauY}.
 */
public record OpenCVDistortion(
    double k1,
    double k2,
    double p1,
    double p2,
    double k3,
    double k4,
    double k5,
    double k6,
    double s1,
    double s2,
    double s3,
    double s4,
    double tauX,
    double tauY) {
  /** The coefficient vector lengths OpenCV accepts */
  private static final int[] ACCEPTED_LENGTHS = {0, 4, 5, 8, 12, 14};

  /** No distortion */
  public static final OpenCVDistortion NONE = fromCoefficients(new double[0]);

  /**
   * Creates distortion from an OpenCV coefficient vector. Shorter OpenCV vectors are prefixes of
   * the 14-coefficient one, and OpenCV treats the missing coefficients as zero.
   *
   * @param coefficients {@code [k1, k2, p1, p2, k3, k4, k5, k6, s1, s2, s3, s4, tauX, tauY]}, or a
   *     4, 5, 8 or 12 element prefix of it
   * @return the distortion
   * @throws IllegalArgumentException if OpenCV does not accept {@code coefficients.length}
   */
  public static OpenCVDistortion fromCoefficients(double[] coefficients) {
    if (Arrays.stream(ACCEPTED_LENGTHS).noneMatch(length -> length == coefficients.length)) {
      throw new IllegalArgumentException(
          "OpenCV distortion accepts "
              + Arrays.toString(ACCEPTED_LENGTHS)
              + " coefficients, got "
              + coefficients.length);
    }
    double[] c = Arrays.copyOf(coefficients, 14);
    return new OpenCVDistortion(
        c[0], c[1], c[2], c[3], c[4], c[5], c[6], c[7], c[8], c[9], c[10], c[11], c[12], c[13]);
  }

  /**
   * Gets the coefficients in OpenCV order.
   *
   * @return the column vector {@code [k1, k2, p1, p2, k3, k4, k5, k6, s1, s2, s3, s4, tauX, tauY]}
   */
  public Matrix<N14, N1> toVector() {
    return MatBuilder.fill(
        Nat.N14(), Nat.N1(), k1, k2, p1, p2, k3, k4, k5, k6, s1, s2, s3, s4, tauX, tauY);
  }
}
