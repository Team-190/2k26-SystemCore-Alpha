package edu.wpi.team190.gompeilib.io.camera.monocular.inputs;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.Test;

public class LensModelTest {
  @Test
  public void testIntrinsicsDefaultToOpenCV() {
    assertEquals(LensModel.OPENCV, new MonocularCameraIntrinsicsAutoLogged().lensModel);
  }

  @Test
  public void testEachModelHasItsOwnDistortion() {
    // Intrinsics log one distortion per model, so a new model needs its own distortion type
    assertArrayEquals(new LensModel[] {LensModel.OPENCV, LensModel.FISHEYE}, LensModel.values());
  }
}
