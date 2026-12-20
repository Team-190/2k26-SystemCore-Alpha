package edu.wpi.team190.gompeilib.io.camera.monocular.inputs;

import org.wpilib.math.linalg.MatBuilder;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N4;
import org.wpilib.math.util.Nat;

/** OpenCV fisheye (Kannala–Brandt) lens distortion ({@link LensModel#FISHEYE}). */
public record FisheyeDistortion(double k1, double k2, double k3, double k4) {
  /** No distortion */
  public static final FisheyeDistortion NONE = new FisheyeDistortion(0, 0, 0, 0);

  /**
   * Creates distortion from an OpenCV fisheye coefficient vector.
   *
   * @param coefficients {@code [k1, k2, k3, k4]}
   * @return the distortion
   * @throws IllegalArgumentException if {@code coefficients} is not 4 long
   */
  public static FisheyeDistortion fromCoefficients(double[] coefficients) {
    if (coefficients.length != 4) {
      throw new IllegalArgumentException(
          "Fisheye distortion accepts 4 coefficients, got " + coefficients.length);
    }
    return new FisheyeDistortion(
        coefficients[0], coefficients[1], coefficients[2], coefficients[3]);
  }

  /**
   * Gets the coefficients in OpenCV order.
   *
   * @return the column vector {@code [k1, k2, k3, k4]}
   */
  public Matrix<N4, N1> toVector() {
    return MatBuilder.fill(Nat.N4(), Nat.N1(), k1, k2, k3, k4);
  }
}
