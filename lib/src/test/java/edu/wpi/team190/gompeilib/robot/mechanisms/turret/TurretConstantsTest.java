package edu.wpi.team190.gompeilib.robot.mechanisms.turret;

import static edu.wpi.team190.gompeilib.math.CustomUnits.*;
import static org.junit.jupiter.api.Assertions.*;
import static org.wpilib.units.Units.*;

import edu.wpi.team190.gompeilib.GompeiLibTestBase;
import edu.wpi.team190.gompeilib.control.Gains;
import edu.wpi.team190.gompeilib.io.motor.outputs.ProfileMode;
import edu.wpi.team190.gompeilib.robot.mechanisms.arm.ArmConstants;
import org.junit.jupiter.api.Test;
import org.mockito.Mockito;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.units.AngleUnit;
import org.wpilib.units.AngularVelocityUnit;

public class TurretConstantsTest extends GompeiLibTestBase {
  @Test
  public void testBuilderSetsEveryField() {
    ArmConstants arm = Mockito.mock(ArmConstants.class);
    Transform3d transform = new Transform3d(0.1, 0.2, 0.3, new Rotation3d(0, 0, 1));
    Gains<?, AngleUnit, AngularVelocityUnit> feedforward =
        Gains.angularPosition(Volts).withKV(VoltsPerRadianPerSecond.ofNative(0.4)).build();

    TurretConstants constants =
        TurretConstants.builder()
            .withArm(arm)
            .withRobotToTurretTransform(transform)
            .withAimingFeedforwardGains(feedforward)
            .withRangeLookahead(Milliseconds.of(250))
            .withPositionProfileMode(ProfileMode.PROFILED)
            .build();

    assertSame(arm, constants.arm);
    assertSame(transform, constants.robotToTurretTransform);
    assertSame(feedforward, constants.aimingFeedforwardGains);
    assertEquals(0.25, constants.rangeLookahead.in(Seconds), 1e-9);
    assertEquals(ProfileMode.PROFILED, constants.positionProfileMode);
  }

  @Test
  public void testDefaults() {
    TurretConstants constants =
        TurretConstants.builder()
            .withArm(Mockito.mock(ArmConstants.class))
            .withRobotToTurretTransform(new Transform3d())
            .withAimingFeedforwardGains(Gains.angularPosition(Volts).build())
            .build();

    assertEquals(0.1, constants.rangeLookahead.in(Seconds), 1e-9);
    assertEquals(ProfileMode.UNPROFILED, constants.positionProfileMode);
  }

  @Test
  public void testRequiresTheNonNullFields() {
    assertThrows(NullPointerException.class, () -> TurretConstants.builder().build());
  }
}
