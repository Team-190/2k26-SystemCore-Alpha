package edu.wpi.team190.gompeilib.io.camera.monocular.inputs;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;

public class FiducialObservationTest {
  @Test
  public void testHoldsBothSolvesOfTheTag() {
    Transform3d best = new Transform3d(new Translation3d(2, 0, 0), Rotation3d.ZERO);
    Transform3d alternate = new Transform3d(new Translation3d(2, 0.1, 0), new Rotation3d(0, 0, 3));
    FiducialObservation tag =
        new FiducialObservation(
            4, 1.0, 17, 3.0, -2.0, 0.5, 0.15, best, alternate, 2.0, TargetCorners.NONE, 0.3, 1.1);

    assertEquals(17, tag.tagId());
    assertEquals(3.0, tag.txDegrees());
    assertEquals(-2.0, tag.tyDegrees());
    assertEquals(0.15, tag.ambiguity());
    assertEquals(best, tag.cameraToTag());
    assertEquals(alternate, tag.cameraToTagAlternate());
    assertEquals(2.0, tag.distanceMeters());
    assertEquals(0.3, tag.cornerNoisePixels());
    assertEquals(1.1, tag.tiltSigmaDegrees());
  }
}
