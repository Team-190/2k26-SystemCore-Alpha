package edu.wpi.team190.gompeilib.io.camera.monocular.config;

import static org.junit.jupiter.api.Assertions.*;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.RadiansPerSecond;

import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.units.measure.Angle;

public class CameraMountTest {
  private static final double TOLERANCE = 1e-9;

  @Test
  public void testFixedMountNeverMoves() {
    Pose3d pose = new Pose3d(0.3, 0.1, 0.5, new Rotation3d(0, -0.3, Math.PI));
    CameraMount mount = new CameraMount.Fixed(pose);
    assertEquals(pose, mount.nominal());
    assertEquals(pose, mount.current());
    assertEquals(0.0, mount.yawVelocity().in(RadiansPerSecond));
  }

  @Test
  public void testMovingMountFollowsItsSuppliers() {
    Pose3d[] live = {Pose3d.ZERO};
    CameraMount mount =
        new CameraMount.Moving(Pose3d.ZERO, () -> live[0], () -> RadiansPerSecond.of(2));
    live[0] = new Pose3d(0, 0, 1.2, Rotation3d.ZERO);
    assertEquals(Pose3d.ZERO, mount.nominal());
    assertEquals(live[0], mount.current());
    assertEquals(2.0, mount.yawVelocity().in(RadiansPerSecond));
    assertEquals(
        0.0,
        new CameraMount.Moving(Pose3d.ZERO, () -> Pose3d.ZERO).yawVelocity().in(RadiansPerSecond));
  }

  @Test
  public void testTurretSwingsTheLensAroundItsAxis() {
    Angle[] angle = {Degrees.of(0)};
    CameraMount turret =
        CameraMount.turret(
            new Transform3d(new Translation3d(-0.1, 0, 0.4), Rotation3d.ZERO),
            new Transform3d(new Translation3d(0.2, 0, 0.1), Rotation3d.ZERO),
            () -> angle[0],
            () -> RadiansPerSecond.of(1));

    assertEquals(0.1, turret.nominal().getX(), TOLERANCE);
    assertEquals(0.0, turret.nominal().getY(), TOLERANCE);
    assertEquals(0.5, turret.nominal().getZ(), TOLERANCE);

    angle[0] = Degrees.of(90);
    Pose3d turned = turret.current();
    assertEquals(-0.1, turned.getX(), TOLERANCE);
    assertEquals(0.2, turned.getY(), TOLERANCE);
    assertEquals(0.5, turned.getZ(), TOLERANCE);
    assertEquals(Math.PI / 2, turned.getRotation().getZ(), TOLERANCE);
    assertEquals(0.1, turret.nominal().getX(), TOLERANCE, "the nominal pose stays at 0°");
    assertEquals(1.0, turret.yawVelocity().in(RadiansPerSecond));
  }

  @Test
  public void shouldRejectNulls() {
    assertThrows(NullPointerException.class, () -> new CameraMount.Fixed(null));
    assertThrows(NullPointerException.class, () -> new CameraMount.Moving(null, () -> Pose3d.ZERO));
    assertThrows(NullPointerException.class, () -> new CameraMount.Moving(Pose3d.ZERO, null));
  }
}
