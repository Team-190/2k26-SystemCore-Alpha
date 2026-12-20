package edu.wpi.team190.gompeilib.io.camera.monocular.inputs;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.Test;

public class FisheyeDistortionTest {
  @Test
  public void testFourCoefficientsConvert() {
    var vector = FisheyeDistortion.fromCoefficients(new double[] {1, 2, 3, 4}).toVector();
    for (int i = 0; i < 4; i++) {
      assertEquals(i + 1, vector.get(i, 0));
    }
  }

  @Test
  public void testOtherLengthsThrow() {
    for (int length : new int[] {0, 3, 5, 14}) {
      assertThrows(
          IllegalArgumentException.class,
          () -> FisheyeDistortion.fromCoefficients(new double[length]));
    }
  }
}
