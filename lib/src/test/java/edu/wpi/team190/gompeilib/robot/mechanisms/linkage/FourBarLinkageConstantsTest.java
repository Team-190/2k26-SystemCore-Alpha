package edu.wpi.team190.gompeilib.robot.mechanisms.linkage;

import static org.junit.jupiter.api.Assertions.*;
import static org.wpilib.units.Units.*;

import edu.wpi.team190.gompeilib.io.encoder.config.AbsoluteEncoderConfig;
import edu.wpi.team190.gompeilib.robot.mechanisms.arm.ArmConstants;
import org.junit.jupiter.api.Test;
import org.mockito.Mockito;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation3d;

public class FourBarLinkageConstantsTest {
  @Test
  public void testBuilderSetsEveryField() {
    ArmConstants arm = Mockito.mock(ArmConstants.class);
    AbsoluteEncoderConfig encoder = Mockito.mock(AbsoluteEncoderConfig.class);
    FourBarLinkageConstants.LinkLengths lengths =
        new FourBarLinkageConstants.LinkLengths(1, 2, 3, 4);
    FourBarLinkageConstants.LinkBounds bounds = new FourBarLinkageConstants.LinkBounds(5, 6, 7, 8);
    FourBarLinkageConstants.LinkConstants links =
        new FourBarLinkageConstants.LinkConstants(9, 10, 11);
    Translation3d offset = new Translation3d(0.1, 0.2, 0.3);

    FourBarLinkageConstants constants =
        FourBarLinkageConstants.builder()
            .withArm(arm)
            .withEncoder(encoder)
            .withStartAngle(Degrees.of(12))
            .withIntakeAngleOffset(Rotation2d.fromDegrees(13))
            .withZeroOffset(Rotation2d.fromDegrees(14))
            .withLinkLengths(lengths)
            .withLinkBounds(bounds)
            .withLinkConstants(links)
            .withPinLength(0.15)
            .withLinkageOffset(offset)
            .build();

    assertSame(arm, constants.arm);
    assertSame(encoder, constants.encoder);
    assertEquals(12.0, constants.startAngle.in(Degrees), 1e-9);
    assertEquals(13.0, constants.intakeAngleOffset.getDegrees(), 1e-9);
    assertEquals(14.0, constants.zeroOffset.getDegrees(), 1e-9);
    assertSame(lengths, constants.linkLengths);
    assertSame(bounds, constants.linkBounds);
    assertSame(links, constants.linkConstants);
    assertEquals(0.15, constants.pinLength, 1e-9);
    assertSame(offset, constants.linkageOffset);
  }

  @Test
  public void testEncoderIsOptional() {
    FourBarLinkageConstants constants =
        FourBarLinkageConstants.builder()
            .withArm(Mockito.mock(ArmConstants.class))
            .withStartAngle(Degrees.of(0))
            .withIntakeAngleOffset(Rotation2d.ZERO)
            .withZeroOffset(Rotation2d.ZERO)
            .withLinkLengths(new FourBarLinkageConstants.LinkLengths(1, 1, 1, 1))
            .withLinkBounds(new FourBarLinkageConstants.LinkBounds(0, 0, 0, 0))
            .withLinkConstants(new FourBarLinkageConstants.LinkConstants(0, 0, 0))
            .withPinLength(0.0)
            .withLinkageOffset(new Translation3d())
            .build();
    assertNull(constants.encoder);
  }

  @Test
  public void testRecords() {
    FourBarLinkageConstants.LinkLengths lengths =
        new FourBarLinkageConstants.LinkLengths(1, 2, 3, 4);
    assertEquals(1, lengths.AB());
    assertEquals(2, lengths.BC());
    assertEquals(3, lengths.CD());
    assertEquals(4, lengths.DA());
    FourBarLinkageConstants.LinkBounds bounds = new FourBarLinkageConstants.LinkBounds(5, 6, 7, 8);
    assertEquals(5, bounds.MIN());
    assertEquals(6, bounds.PHASE_1());
    assertEquals(7, bounds.PHASE_2());
    assertEquals(8, bounds.MAX());
    FourBarLinkageConstants.LinkConstants links =
        new FourBarLinkageConstants.LinkConstants(9, 10, 11);
    assertEquals(9, links.RADIUS_1());
    assertEquals(10, links.RADIUS_2());
    assertEquals(11, links.CENTER_OFFSET());
    FourBarLinkageConstants.LinkageState state =
        new FourBarLinkageConstants.LinkageState(new Pose3d(), Rotation2d.fromDegrees(-90));
    assertEquals(new Pose3d(), state.pose());
    assertEquals(Rotation2d.fromDegrees(-90), state.rotation());
  }

  @Test
  public void testRequiresTheNonNullFields() {
    assertThrows(NullPointerException.class, () -> FourBarLinkageConstants.builder().build());
  }
}
