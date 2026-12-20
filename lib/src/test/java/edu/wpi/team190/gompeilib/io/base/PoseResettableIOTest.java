package edu.wpi.team190.gompeilib.io.base;

import static org.junit.jupiter.api.Assertions.*;

import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;

public class PoseResettableIOTest {
  @Test
  public void testDefaultIgnoresThePose() {
    PoseResettableIO io = new PoseResettableIO() {};
    assertDoesNotThrow(() -> io.setPose(Pose3d.ZERO));
  }

  @Test
  public void testImplementationsReceiveThePose() {
    List<Pose3d> received = new ArrayList<>();
    PoseResettableIO io =
        new PoseResettableIO() {
          @Override
          public void setPose(Pose3d pose) {
            received.add(pose);
          }
        };
    Pose3d pose = new Pose3d(0.3, 0.1, 0.5, new Rotation3d(0, 0.2, 0));
    io.setPose(pose);
    assertEquals(List.of(pose), received);
  }
}
