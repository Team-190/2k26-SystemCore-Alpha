package edu.wpi.team190.gompeilib.io.camera.monocular.inputs;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.Test;

public class CameraMatrixTest {
  private static final double[] ROW_MAJOR = {800, 0.5, 640, 0, 810, 360, 0, 0, 1};

  @Test
  public void testRowMajorRoundTrips() {
    CameraMatrix matrix = CameraMatrix.fromRowMajor(ROW_MAJOR);
    assertEquals(new CameraMatrix(800, 810, 640, 360, 0.5), matrix);
    assertArrayEquals(ROW_MAJOR, matrix.toRowMajor());
    assertArrayEquals(ROW_MAJOR, matrix.toMatrix().getData());
  }

  @Test
  public void testWrongLengthThrows() {
    assertThrows(IllegalArgumentException.class, () -> CameraMatrix.fromRowMajor(new double[8]));
  }

  @Test
  public void testNonCameraMatrixThrows() {
    assertThrows(
        IllegalArgumentException.class,
        () -> CameraMatrix.fromRowMajor(new double[] {800, 0, 640, 0, 810, 360, 0, 0, 2}));
  }

  @Test
  public void testEachLowerRowEntryIsChecked() {
    double[] valid = {800, 0, 640, 0, 810, 360, 0, 0, 1};
    for (int entry : new int[] {3, 6, 7}) {
      double[] bad = valid.clone();
      bad[entry] = 5;
      assertThrows(
          IllegalArgumentException.class, () -> CameraMatrix.fromRowMajor(bad), "" + entry);
    }
  }
}
