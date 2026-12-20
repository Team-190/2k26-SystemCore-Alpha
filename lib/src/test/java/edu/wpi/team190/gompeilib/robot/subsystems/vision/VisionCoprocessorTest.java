package edu.wpi.team190.gompeilib.robot.subsystems.vision;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.ArgumentMatchers.any;
import static org.mockito.ArgumentMatchers.eq;
import static org.mockito.ArgumentMatchers.startsWith;
import static org.mockito.Mockito.*;

import edu.wpi.team190.gompeilib.GompeiLibTestBase;
import edu.wpi.team190.gompeilib.io.camera.coprocessor.config.CoprocessorConfig;
import edu.wpi.team190.gompeilib.io.camera.coprocessor.inputs.CoprocessorTelemetry;
import edu.wpi.team190.gompeilib.io.camera.coprocessor.interfaces.CoprocessorIO;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.MonocularCameraObservations;
import edu.wpi.team190.gompeilib.io.camera.monocular.interfaces.MonocularCameraCapabilities;
import edu.wpi.team190.gompeilib.io.camera.monocular.interfaces.MonocularCameraIO;
import edu.wpi.team190.gompeilib.io.camera.monocular.interfaces.MonocularCameraIOFactory;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.littletonrobotics.junction.Logger;
import org.mockito.MockedStatic;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

public class VisionCoprocessorTest extends GompeiLibTestBase {
  private static final MonocularCameraIOFactory REPLAY_CAMERAS =
      MonocularCameraIO.replayFactory(
          (status, robotToCamera, pipelines) -> MonocularCameraObservations.EMPTY,
          MonocularCameraCapabilities.NONE);

  /** A coprocessor that counts its reads and reports a settable connection */
  private static class CountingIO implements CoprocessorIO {
    int reads = 0;
    boolean connected = true;

    @Override
    public void updateInputs(CoprocessorTelemetry telemetry) {
      reads++;
      telemetry.connected = connected;
    }
  }

  private static VisionCoprocessorConfig shared(String name, String... cameras) {
    List<VisionCameraConfig> configs = new ArrayList<>();
    for (String camera : cameras) {
      configs.add(VisionTest.config(camera));
    }
    return VisionCoprocessorConfig.builder()
        .withCoprocessor(CoprocessorConfig.builder().withName(name).build())
        .withCameras(configs)
        .build();
  }

  @Test
  public void testBuildsTheCoprocessorAndEachCameraFromTheHardware() {
    VisionCoprocessorConfig systemcore = shared("systemcore", "usb0", "usb1");
    List<String> built = new ArrayList<>();
    CountingIO io = new CountingIO();
    VisionCoprocessor coprocessor =
        new VisionCoprocessor(
            systemcore,
            new VisionCoprocessorHardware(
                config -> {
                  built.add(config.name);
                  return io;
                },
                config -> {
                  built.add(config.name);
                  return REPLAY_CAMERAS.create(config);
                }));

    assertEquals(List.of("systemcore", "usb0", "usb1"), built);
    assertEquals("systemcore", coprocessor.getName());
    assertSame(systemcore, coprocessor.getConfig());
    assertEquals(
        List.of("usb0", "usb1"),
        coprocessor.getCameras().stream().map(VisionCamera::getName).toList());
  }

  @Test
  public void testASharedCoprocessorIsReadAndLoggedOncePerCycle() {
    CountingIO io = new CountingIO();
    VisionCoprocessor coprocessor =
        new VisionCoprocessor(
            shared("systemcore", "usb0", "usb1"),
            new VisionCoprocessorHardware(config -> io, REPLAY_CAMERAS));
    Vision vision =
        new Vision(
            VisionConfig.DEFAULT,
            () -> null,
            () -> Rotation2d.ZERO,
            () -> new ChassisVelocities(0, 0, 0),
            observations -> {},
            coprocessor);

    try (MockedStatic<Logger> logger = mockStatic(Logger.class)) {
      vision.periodic();

      assertEquals(1, io.reads);
      logger.verify(
          () -> Logger.processInputs(eq("Vision/Coprocessors/systemcore"), any()), times(1));
      logger.verify(
          () -> Logger.processInputs(startsWith("Vision/Coprocessors/"), any()), times(1));
      logger.verify(() -> Logger.processInputs(eq("Vision/Cameras/usb0"), any()));
      logger.verify(() -> Logger.processInputs(eq("Vision/Cameras/usb1"), any()));
    }
  }

  @Test
  public void testRaisesAnAlertWhileDisconnected() {
    CountingIO io = new CountingIO();
    VisionCoprocessor coprocessor =
        new VisionCoprocessor(
            shared("limelight-alert", "limelight-alert"),
            new VisionCoprocessorHardware(config -> io, REPLAY_CAMERAS));
    try (MockedStatic<Logger> _ = mockStatic(Logger.class)) {
      io.connected = false;
      coprocessor.periodic();
      assertTrue(coprocessor.isDisconnectedAlertActive());
      assertFalse(coprocessor.getTelemetry().connected);

      io.connected = true;
      coprocessor.periodic();
      assertFalse(coprocessor.isDisconnectedAlertActive());
    }
  }

  @Test
  public void testWrapsACoprocessorAndCamerasAlreadyBuilt() {
    VisionCoprocessorConfig config = shared("systemcore", "usb0");
    VisionCamera camera = new VisionCamera(config.cameras.get(0), REPLAY_CAMERAS);
    CountingIO io = new CountingIO();

    VisionCoprocessor coprocessor = new VisionCoprocessor(config, io, List.of(camera));
    assertEquals(List.of(camera), coprocessor.getCameras());

    assertThrows(
        IllegalArgumentException.class,
        () -> new VisionCoprocessor(config, io, List.of(camera, camera)),
        "one camera config but two cameras");
    assertThrows(
        IllegalArgumentException.class, () -> new VisionCoprocessor(config, io, List.of()));
  }

  @Test
  public void testRejectsNoCamerasAndRepeatedCameras() {
    VisionCoprocessorHardware hardware =
        new VisionCoprocessorHardware(CoprocessorIO.REPLAY_FACTORY, REPLAY_CAMERAS);
    assertThrows(
        IllegalArgumentException.class, () -> new VisionCoprocessor(shared("empty"), hardware));
    assertThrows(
        IllegalArgumentException.class,
        () -> new VisionCoprocessor(shared("repeats", "usb0", "usb0"), hardware));
  }

  @Test
  public void testVisionRejectsRepeatedNames() {
    VisionCoprocessorHardware hardware =
        new VisionCoprocessorHardware(CoprocessorIO.REPLAY_FACTORY, REPLAY_CAMERAS);
    assertThrows(
        IllegalArgumentException.class,
        () ->
            new Vision(
                VisionConfig.DEFAULT,
                () -> null,
                () -> Rotation2d.ZERO,
                () -> new ChassisVelocities(0, 0, 0),
                observations -> {},
                new VisionCoprocessor(shared("a", "front"), hardware),
                new VisionCoprocessor(shared("b", "front"), hardware)));
    assertThrows(
        IllegalArgumentException.class,
        () ->
            new Vision(
                VisionConfig.DEFAULT,
                () -> null,
                () -> Rotation2d.ZERO,
                () -> new ChassisVelocities(0, 0, 0),
                observations -> {},
                new VisionCoprocessor(shared("a", "front"), hardware),
                new VisionCoprocessor(shared("a", "back"), hardware)));
  }
}
