package edu.wpi.team190.gompeilib.io.camera.monocular.inputs;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;

public class OpenCVDistortionTest {
  private static double[] sequence(int length) {
    double[] values = new double[length];
    for (int i = 0; i < length; i++) {
      values[i] = i + 1;
    }
    return values;
  }

  @ParameterizedTest
  @ValueSource(ints = {0, 4, 5, 8, 12, 14})
  public void everyAcceptedLengthIsAZeroPaddedPrefix(int length) {
    var vector = OpenCVDistortion.fromCoefficients(sequence(length)).toVector();
    for (int i = 0; i < 14; i++) {
      assertEquals(i < length ? i + 1 : 0.0, vector.get(i, 0));
    }
  }

  @ParameterizedTest
  @ValueSource(ints = {1, 3, 6, 15})
  public void otherLengthsThrow(int length) {
    assertThrows(
        IllegalArgumentException.class, () -> OpenCVDistortion.fromCoefficients(sequence(length)));
  }

  @org.junit.jupiter.api.Test
  public void testComponentsAreInOpenCvOrder() {
    OpenCVDistortion d = OpenCVDistortion.fromCoefficients(sequence(14));
    assertEquals(1, d.k1());
    assertEquals(3, d.p1());
    assertEquals(5, d.k3());
    assertEquals(6, d.k4());
    assertEquals(9, d.s1());
    assertEquals(13, d.tauX());
    assertEquals(14, d.tauY());
  }
}
