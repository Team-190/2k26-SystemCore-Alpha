package edu.wpi.team190.gompeilib.robot.subsystems.drive.swerve;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModulePosition;

public class OdometrySampleTest {
  @Test
  public void testHoldsItsValues() {
    SwerveModulePosition[] positions = {new SwerveModulePosition()};
    OdometrySample sample = new OdometrySample(1.5, Rotation2d.PI, positions);
    assertEquals(1.5, sample.timestamp());
    assertEquals(Rotation2d.PI, sample.heading());
    assertSame(positions, sample.modulePositions());
  }
}
