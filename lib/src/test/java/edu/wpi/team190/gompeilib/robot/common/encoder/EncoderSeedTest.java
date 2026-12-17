package edu.wpi.team190.gompeilib.robot.common.encoder;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.Mockito.*;
import static org.wpilib.units.Units.*;

import edu.wpi.team190.gompeilib.GompeiLibTestBase;
import edu.wpi.team190.gompeilib.io.encoder.inputs.AbsoluteEncoderTelemetry;
import edu.wpi.team190.gompeilib.io.encoder.interfaces.AbsoluteEncoderIO;
import edu.wpi.team190.gompeilib.robot.common.core.MechanismCore;
import edu.wpi.team190.gompeilib.robot.common.core.MechanismTestSupport.TestMotors;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.littletonrobotics.junction.Logger;
import org.mockito.MockedStatic;
import org.wpilib.driverstation.DriverStationErrors;

public class EncoderSeedTest extends GompeiLibTestBase {
  private MockedStatic<Logger> logger;
  private TestMotors motors;
  private MechanismCore core;

  @BeforeEach
  public void setUp() {
    logger = mockStatic(Logger.class);
    motors = new TestMotors();
    core = motors.core();
  }

  @AfterEach
  public void tearDown() {
    logger.close();
  }

  @Test
  public void testReadsLogsAndSeedsFromTheEncoder() {
    AbsoluteEncoderIO encoder = mock(AbsoluteEncoderIO.class);
    doAnswer(
            invocation -> {
              AbsoluteEncoderTelemetry telemetry = invocation.getArgument(0);
              telemetry.connected = true;
              telemetry.absolutePosition = Rotations.of(0.125);
              return null;
            })
        .when(encoder)
        .updateInputs(any());
    EncoderSeed seed = new EncoderSeed(core, encoder);
    assertTrue(core.components().contains(seed));

    core.periodic();
    logger.verify(() -> Logger.processInputs(eq("Test/Mechanism/Encoder"), any()));

    assertTrue(seed.seedPosition());
    verify(motors.motor).setPosition(Rotations.of(0.125));
  }

  @Test
  public void testSeedingReadsTheEncoderFirst() {
    AbsoluteEncoderIO encoder = mock(AbsoluteEncoderIO.class);
    doAnswer(
            invocation -> {
              AbsoluteEncoderTelemetry telemetry = invocation.getArgument(0);
              telemetry.connected = true;
              telemetry.absolutePosition = Rotations.of(0.4);
              return null;
            })
        .when(encoder)
        .updateInputs(any());
    EncoderSeed seed = new EncoderSeed(core, encoder);

    // No loop has run, so the seed must read the encoder itself
    assertTrue(seed.seedPosition());
    verify(encoder).updateInputs(any());
    logger.verify(() -> Logger.processInputs(eq("Test/Mechanism/Encoder"), any()));
    verify(motors.motor).setPosition(Rotations.of(0.4));
  }

  @Test
  public void testDoesNotSeedFromADisconnectedEncoder() {
    // The encoder reports nothing, so its telemetry keeps its disconnected default
    EncoderSeed seed = new EncoderSeed(core, mock(AbsoluteEncoderIO.class));
    try (MockedStatic<DriverStationErrors> errors = mockStatic(DriverStationErrors.class)) {
      assertFalse(seed.seedPosition());
      errors.verify(() -> DriverStationErrors.reportError(contains("not connected"), eq(false)));
    }
    verify(motors.motor, never()).setPosition(any());
  }

  @Test
  public void shouldRequireAnEncoder() {
    assertThrows(NullPointerException.class, () -> new EncoderSeed(core, null));
    assertThrows(
        NullPointerException.class, () -> new EncoderSeed(null, mock(AbsoluteEncoderIO.class)));
  }
}
