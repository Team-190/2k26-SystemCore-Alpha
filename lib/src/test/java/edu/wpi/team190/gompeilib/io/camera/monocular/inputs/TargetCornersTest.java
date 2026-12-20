package edu.wpi.team190.gompeilib.io.camera.monocular.inputs;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Translation2d;

public class TargetCornersTest {
  @Test
  public void testFourCornersConvertInOrder() {
    TargetCorners corners = TargetCorners.of(new double[][] {{1, 2}, {3, 4}, {5, 6}, {7, 8}});
    assertEquals(new Translation2d(1, 2), corners.corner0());
    assertEquals(new Translation2d(3, 4), corners.corner1());
    assertEquals(new Translation2d(5, 6), corners.corner2());
    assertEquals(new Translation2d(7, 8), corners.corner3());
  }

  @Test
  public void testMalformedCornersAreNone() {
    assertEquals(TargetCorners.NONE, TargetCorners.of(null));
    assertEquals(TargetCorners.NONE, TargetCorners.of(new double[][] {{1, 2}, {3, 4}}));
    assertEquals(
        TargetCorners.NONE, TargetCorners.of(new double[][] {{1, 2}, {3}, {5, 6}, {7, 8}}));
    assertEquals(
        TargetCorners.NONE, TargetCorners.of(new double[][] {{1, 2}, null, {5, 6}, {7, 8}}));
  }
}
