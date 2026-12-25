package edu.wpi.team190.gompeilib.io.camera.monocular.limelight;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.Mockito.*;
import static org.wpilib.units.Units.*;

import com.fasterxml.jackson.databind.ObjectMapper;
import com.limelightvision.DownscaleOverride;
import com.limelightvision.IMUMode;
import com.limelightvision.LEDMode;
import com.limelightvision.Limelight;
import com.limelightvision.LimelightResults;
import com.limelightvision.PipelineConfiguration;
import edu.wpi.team190.gompeilib.io.camera.monocular.config.CameraMount;
import edu.wpi.team190.gompeilib.io.camera.monocular.config.CameraPipeline;
import edu.wpi.team190.gompeilib.io.camera.monocular.config.MonocularCameraConfig;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.CameraMatrix;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.FrameObservation;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.InternalIMUMode;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.MonocularCameraTelemetry;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.OpenCVDistortion;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.PipelineType;
import edu.wpi.team190.gompeilib.io.camera.monocular.interfaces.MonocularCameraCapabilities;
import edu.wpi.team190.gompeilib.io.camera.monocular.interfaces.MonocularCameraIO;
import edu.wpi.team190.gompeilib.io.camera.monocular.outputs.CameraLEDMode;
import edu.wpi.team190.gompeilib.io.camera.monocular.outputs.MonocularCameraRequest;
import edu.wpi.team190.gompeilib.io.camera.monocular.outputs.TagDownscale;
import java.util.Arrays;
import java.util.List;
import java.util.Map;
import org.junit.jupiter.api.Test;
import org.msgpack.jackson.dataformat.MessagePackFactory;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.PubSubOption;
import org.wpilib.networktables.RawPublisher;

public class MonocularCameraIOLimelightTest {
  private static final MonocularCameraConfig CONFIG =
      MonocularCameraConfig.builder()
          .withName("limelight-front")
          .withMount(new CameraMount.Fixed(Pose3d.ZERO))
          .withPipelines(List.of(new CameraPipeline.Stored("tags", 0, PipelineType.FIDUCIAL)))
          .build();

  /** A frame carrying every block the camera and coprocessor halves read */
  private static LimelightResults fullFrame() throws Exception {
    Map<String, Object> frame =
        Map.ofEntries(
            Map.entry("v", 1),
            Map.entry("fidx", 42),
            Map.entry("cl", 8.0),
            Map.entry("tl", 15.0),
            Map.entry("pID", 3),
            Map.entry("pTYPE", "pipe_fiducial"),
            Map.entry("focus_metric", 0.75),
            Map.entry("ntconnected", 1),
            Map.entry(
                "hw",
                Map.of(
                    "temp",
                    61.0,
                    "cpu",
                    37.0,
                    "ram",
                    22.0,
                    "fps",
                    90.0,
                    "dfree",
                    2048,
                    "dtot",
                    8192,
                    "cid",
                    "ov9281",
                    "hailo",
                    Map.of(
                        "present",
                        1,
                        "type",
                        "hailo8",
                        "temp",
                        55.0,
                        "power",
                        2.5,
                        "throttle",
                        0))),
            Map.entry(
                "rewind",
                Map.of(
                    "enabled", 1,
                    "storedSeconds", 12.0,
                    "frameCount", 600,
                    "bufferUsage", 0.4,
                    "flushing", 0,
                    "latpen", 250)),
            Map.entry("botorient", Map.of("imumode", 2)),
            Map.entry(
                "intrinsics",
                Map.of(
                    "customcal", 1,
                    "hfov", 80.0,
                    "vfov", 56.0,
                    "resw", 1280.0,
                    "resh", 800.0,
                    "cameramatrix", new double[] {800, 0, 640, 0, 810, 400, 0, 0, 1},
                    "distcoeffs", new double[] {0.1, -0.2, 0.003, 0.004, 0.05})));
    byte[] bytes = new ObjectMapper(new MessagePackFactory()).writeValueAsBytes(frame);
    return Limelight.decode(bytes, 12_340_000_000L);
  }

  private static Limelight limelightReturning(LimelightResults results) {
    Limelight limelight = mock(Limelight.class);
    when(limelight.getLatestResults()).thenReturn(results);
    when(limelight.isConnected()).thenReturn(true);
    when(limelight.getName()).thenReturn("limelight-front");
    when(limelight.getProtocolVersion()).thenReturn(7);
    when(limelight.readResultsQueue()).thenReturn(new LimelightResults[] {results});
    return limelight;
  }

  @Test
  public void testEveryQueuedFrameIsObservedOnceInOrder() throws Exception {
    Pose3d mounted = new Pose3d(0.1, 0, 0.4, Rotation3d.ZERO);
    String name = "limelight-queue";
    MonocularCameraConfig config =
        CONFIG.toBuilder().withName(name).withMount(new CameraMount.Fixed(mounted)).build();
    ObjectMapper mapper = new ObjectMapper(new MessagePackFactory());
    try (Limelight limelight = new Limelight(name);
        RawPublisher camera =
            NetworkTableInstance.getDefault()
                .getTable(name)
                .getRawTopic("results_msgpack")
                .publish("msgpack", PubSubOption.SEND_ALL)) {
      MonocularCameraIOLimelight io =
          new MonocularCameraIOLimelight(config, LimelightModel.LIMELIGHT_4, limelight);
      MonocularCameraTelemetry telemetry = new MonocularCameraTelemetry();
      for (int i = 1; i <= 3; i++) {
        camera.set(mapper.writeValueAsBytes(Map.of("v", 1, "fidx", i, "pID", 0)));
      }

      io.updateInputs(telemetry);
      assertArrayEquals(
          new long[] {1, 2, 3},
          Arrays.stream(telemetry.frames.frames).mapToLong(FrameObservation::frameIndex).toArray());
      assertEquals(mounted, telemetry.frames.frames[0].robotToCamera());
      assertEquals(3, telemetry.status.frameIndex, "status follows the newest frame");

      io.updateInputs(telemetry);
      assertEquals(0, telemetry.frames.frames.length, "an empty queue clears the last frames");
      assertEquals(3, telemetry.status.frameIndex);
    }
  }

  @Test
  public void testQueueIsReadBeforeTheLatestResults() throws Exception {
    // LimelightLib caches the newest queued frame; the other order would decode it twice
    Limelight limelight = limelightReturning(fullFrame());
    new MonocularCameraIOLimelight(CONFIG, LimelightModel.LIMELIGHT_4, limelight)
        .updateInputs(new MonocularCameraTelemetry());
    org.mockito.InOrder order = inOrder(limelight);
    order.verify(limelight).readResultsQueue();
    order.verify(limelight).getLatestResults();
    verify(limelight, never()).readRawFrameQueue();
  }

  @Test
  public void testCameraHalfFillsStatusIntrinsicsAndRewind() throws Exception {
    LimelightResults results = fullFrame();
    MonocularCameraIOLimelight io =
        new MonocularCameraIOLimelight(
            CONFIG, LimelightModel.LIMELIGHT_4, limelightReturning(results));
    MonocularCameraTelemetry telemetry = new MonocularCameraTelemetry();
    io.updateInputs(telemetry);

    assertTrue(telemetry.status.connected);
    assertEquals("limelight-front", telemetry.identity.coprocessorName);
    assertEquals("ov9281", telemetry.identity.cameraSensorID);
    assertEquals(90.0, telemetry.timing.captureFPS);
    assertEquals(42, telemetry.status.frameIndex);
    assertEquals(8.0, telemetry.timing.captureLatency.in(Milliseconds), 1e-9);
    assertEquals(15.0, telemetry.timing.processingLatency.in(Milliseconds), 1e-9);
    assertEquals(3, telemetry.pipeline.pipelineIndex);
    assertEquals(PipelineType.FIDUCIAL, telemetry.pipeline.pipelineType);
    assertEquals(0.75, telemetry.intrinsics.focusMetric);
    // Received at 12.34 s (decode takes nanoseconds), after 8 ms capture and 15 ms targeting
    assertEquals(12.34 - 0.023, telemetry.status.frameTimestamp.in(Seconds), 1e-9);

    assertEquals(InternalIMUMode.INTERNAL, telemetry.imu.imuMode);

    assertTrue(telemetry.rewind.enabled);
    assertEquals(12.0, telemetry.rewind.storedDuration.in(Seconds), 1e-9);
    assertEquals(600, telemetry.rewind.frameCount);
    assertEquals(250.0, telemetry.rewind.latencyPenalty.in(Microseconds), 1e-9);

    assertTrue(telemetry.intrinsics.customCalibration);
    assertEquals(80.0, telemetry.intrinsics.horizontalFOV.in(Degrees), 1e-9);
    assertEquals(56.0, telemetry.intrinsics.verticalFOV.in(Degrees), 1e-9);
    assertEquals(1280, telemetry.intrinsics.resolutionWidthPixels);
    assertEquals(800, telemetry.intrinsics.resolutionHeightPixels);
    assertEquals(new CameraMatrix(800, 810, 640, 400, 0), telemetry.intrinsics.cameraMatrix);
    assertEquals(0.05, telemetry.intrinsics.openCVDistortion.k3());
  }

  @Test
  public void testMalformedIntrinsicsAreUnreportedNotThrown() {
    LimelightResults results = new LimelightResults();
    results.intrinsics.cameraMatrix = new double[] {1, 2, 3};
    results.intrinsics.distortionCoefficients = new double[6];
    MonocularCameraIOLimelight io =
        new MonocularCameraIOLimelight(
            CONFIG, LimelightModel.LIMELIGHT_4, limelightReturning(results));
    MonocularCameraTelemetry telemetry = new MonocularCameraTelemetry();

    assertDoesNotThrow(() -> io.updateInputs(telemetry));
    assertEquals(CameraMatrix.UNREPORTED, telemetry.intrinsics.cameraMatrix);
    assertEquals(OpenCVDistortion.NONE, telemetry.intrinsics.openCVDistortion);
  }

  @Test
  public void testControlsDelegateToTheLimelight() {
    Limelight limelight = mock(Limelight.class);
    MonocularCameraIOLimelight io =
        new MonocularCameraIOLimelight(CONFIG, LimelightModel.LIMELIGHT_4, limelight);

    Pose3d pose = new Pose3d(0.3, 0.1, 0.5, new org.wpilib.math.geometry.Rotation3d());
    io.setPose(pose);
    verify(limelight).setCameraPoseRobotSpaceOverride(pose);

    io.setRobotOrientation(Degrees.of(90.0), DegreesPerSecond.of(10.0));
    verify(limelight).setRobotOrientation(90.0, 10.0, 0, 0, 0, 0);

    io.setControl(
        new MonocularCameraRequest.SetIMUMode(InternalIMUMode.INTERNAL_SINGLE_TAG_ASSIST));
    verify(limelight).setIMUMode(IMUMode.INTERNAL_MT1_ASSIST);

    io.setControl(
        new MonocularCameraRequest.SetPipeline(
            new CameraPipeline.Stored("tags", 2, PipelineType.FIDUCIAL)));
    verify(limelight).clearPipelineConfigurationOverride();
    verify(limelight).setPipelineIndex(2);

    CameraPipeline.Deployed notes =
        LimelightPipelines.fromContents(
            "notes", 1, "notes.vpr", "{\"pipeline_type\":\"pipe_neuraldetector\"}");
    io.setControl(new MonocularCameraRequest.SetPipeline(notes));
    verify(limelight).setPipelineIndex(1);
    verify(limelight).setPipelineConfigurationOverride(any(PipelineConfiguration.class));

    io.setControl(new MonocularCameraRequest.SetTagIdFilter(new int[] {}));
    verify(limelight).clearFiducialIdFiltersOverride();
    io.setControl(new MonocularCameraRequest.SetTagIdFilter(new int[] {4, 7}));
    verify(limelight).setFiducialIdFiltersOverride(new int[] {4, 7});

    io.setControl(new MonocularCameraRequest.SetTagDownscale(TagDownscale.X2));
    verify(limelight).setFiducialDownscalingOverride(DownscaleOverride.X2);

    io.setControl(new MonocularCameraRequest.SetThrottle(50));
    verify(limelight).setThrottle(50);

    io.setControl(new MonocularCameraRequest.TriggerRewindCapture(Seconds.of(20.0)));
    verify(limelight).triggerRewindCapture(20.0);
  }

  @Test
  public void testRequestsLimelightLacksAreRefused() {
    MonocularCameraIOLimelight io =
        new MonocularCameraIOLimelight(CONFIG, LimelightModel.LIMELIGHT_4, mock(Limelight.class));
    assertThrows(
        UnsupportedOperationException.class,
        () -> io.setControl(new MonocularCameraRequest.SetFrameRateLimit(30)));
    assertThrows(
        UnsupportedOperationException.class,
        () -> io.setControl(new MonocularCameraRequest.TriggerProcessedSnapshot()));
    assertTrue(io.capabilities().deployedPipelines());
  }

  @Test
  public void testLedsRunOnlyOnModelsWithThem() {
    Limelight limelight = mock(Limelight.class);
    new MonocularCameraIOLimelight(CONFIG, LimelightModel.LIMELIGHT_3, limelight)
        .setControl(new MonocularCameraRequest.SetLEDMode(CameraLEDMode.ON));
    verify(limelight).setLEDMode(LEDMode.FORCE_ON);

    MonocularCameraIOLimelight ll4 =
        new MonocularCameraIOLimelight(CONFIG, LimelightModel.LIMELIGHT_4, mock(Limelight.class));
    assertThrows(
        UnsupportedOperationException.class,
        () -> ll4.setControl(new MonocularCameraRequest.SetLEDMode(CameraLEDMode.ON)));
  }

  @Test
  public void testSystemCoreUsbCameraRefusesHardwareItLacks() {
    Limelight limelight = mock(Limelight.class);
    MonocularCameraIOLimelight io =
        new MonocularCameraIOLimelight(CONFIG, LimelightModel.SYSTEMCORE_USB, limelight);

    io.setControl(
        new MonocularCameraRequest.SetPipeline(
            new CameraPipeline.Stored("tags", 1, PipelineType.FIDUCIAL)));
    verify(limelight).setPipelineIndex(1);
    io.setControl(new MonocularCameraRequest.SetThrottle(10));
    verify(limelight).setThrottle(10);
    io.setControl(new MonocularCameraRequest.SetIMUMode(InternalIMUMode.EXTERNAL));
    verify(limelight).setIMUMode(IMUMode.EXTERNAL);

    for (MonocularCameraRequest request :
        List.of(
            new MonocularCameraRequest.SetLEDMode(CameraLEDMode.ON),
            new MonocularCameraRequest.SetIMUMode(InternalIMUMode.INTERNAL),
            new MonocularCameraRequest.SetIMUAssistAlpha(0.01),
            new MonocularCameraRequest.SetRewindEnabled(true),
            new MonocularCameraRequest.TriggerRewindCapture(Seconds.of(10)))) {
      assertThrows(
          UnsupportedOperationException.class, () -> io.setControl(request), request.toString());
    }
    assertEquals(new MonocularCameraCapabilities(true, false, false, true), io.capabilities());
  }

  @Test
  public void testCapabilitiesFollowTheModel() {
    assertEquals(
        new MonocularCameraCapabilities(true, true, true, true),
        new MonocularCameraIOLimelight(CONFIG, LimelightModel.LIMELIGHT_4, mock(Limelight.class))
            .capabilities());
    assertEquals(
        new MonocularCameraCapabilities(true, false, false, true),
        MonocularCameraIOLimelight.replayFactory(LimelightModel.LIMELIGHT_3G)
            .create(CONFIG)
            .capabilities());
    // The simulator presets agree on which models have an IMU
    for (LimelightModel model : LimelightModel.values()) {
      model
          .defaultSimHardware()
          .ifPresent(
              hardware -> assertEquals(model.hasInternalIMU(), hardware.hasIMU(), model.name()));
    }
  }

  @Test
  public void testConnectionComesFromTheLimelight() {
    Limelight limelight = mock(Limelight.class);
    when(limelight.isConnected()).thenReturn(true);
    assertTrue(
        new MonocularCameraIOLimelight(CONFIG, LimelightModel.LIMELIGHT_4, limelight)
            .isConnected());
  }

  @Test
  public void testEveryOtherRequestReachesTheLimelight() {
    Limelight limelight = mock(Limelight.class);
    MonocularCameraIOLimelight io =
        new MonocularCameraIOLimelight(CONFIG, LimelightModel.LIMELIGHT_4, limelight);

    io.setControl(new MonocularCameraRequest.SetIMUAssistAlpha(0.01));
    verify(limelight).setIMUAssistAlpha(0.01);
    io.setControl(new MonocularCameraRequest.SetPriorityTagId(9));
    verify(limelight).setPriorityTagIdOverride(9);
    io.setControl(new MonocularCameraRequest.SetPriorityTagId(-1));
    verify(limelight).clearPriorityTagIdOverride();
    io.setControl(new MonocularCameraRequest.SetCropWindow(-0.5, 0.5, -0.25, 0.75));
    verify(limelight).setCropWindowOverride(-0.5, 0.5, -0.25, 0.75);
    io.setControl(new MonocularCameraRequest.ClearCropWindow());
    verify(limelight).clearCropWindowOverride();
    io.setControl(new MonocularCameraRequest.SetKeystone(0.1, -0.2));
    verify(limelight).setKeystoneOverride(0.1, -0.2);
    io.setControl(new MonocularCameraRequest.SetTagDownscale(TagDownscale.PIPELINE_CONTROL));
    verify(limelight).clearFiducialDownscalingOverride();
    Translation3d offset = new Translation3d(0, 0, 0.1);
    io.setControl(new MonocularCameraRequest.SetTagOffset(offset));
    verify(limelight).setFiducial3DOffsetOverride(offset);
    io.setControl(new MonocularCameraRequest.SetScriptInputs(new double[] {1, 2}));
    verify(limelight).setPythonScriptData(new double[] {1, 2});
    io.setControl(new MonocularCameraRequest.ResetCounter());
    verify(limelight).resetCounter();
    io.setControl(new MonocularCameraRequest.TriggerSnapshot());
    verify(limelight).triggerSnapshot();
    io.setControl(new MonocularCameraRequest.SetRewindEnabled(true));
    verify(limelight).setRewindEnabled(true);
    io.setControl(new MonocularCameraRequest.SetIMUMode(InternalIMUMode.EXTERNAL));
    verify(limelight).setIMUMode(IMUMode.EXTERNAL);
  }

  @Test
  public void testProcessingAndDriverModeAreRefused() {
    MonocularCameraIOLimelight io =
        new MonocularCameraIOLimelight(CONFIG, LimelightModel.LIMELIGHT_4, mock(Limelight.class));
    assertThrows(
        UnsupportedOperationException.class,
        () -> io.setControl(new MonocularCameraRequest.SetProcessingEnabled(false)));
    assertThrows(
        UnsupportedOperationException.class,
        () -> io.setControl(new MonocularCameraRequest.SetDriverMode(true)));
  }

  @Test
  public void testDeployedPipelineIsParsedOnce() {
    Limelight limelight = mock(Limelight.class);
    MonocularCameraIOLimelight io =
        new MonocularCameraIOLimelight(CONFIG, LimelightModel.LIMELIGHT_4, limelight);
    CameraPipeline.Deployed notes =
        LimelightPipelines.fromContents(
            "notes", 1, "notes.vpr", "{\"pipeline_type\":\"pipe_neuraldetector\"}");

    io.setControl(new MonocularCameraRequest.SetPipeline(notes));
    io.setControl(new MonocularCameraRequest.SetPipeline(notes));

    org.mockito.ArgumentCaptor<PipelineConfiguration> sent =
        org.mockito.ArgumentCaptor.forClass(PipelineConfiguration.class);
    verify(limelight, times(2)).setPipelineConfigurationOverride(sent.capture());
    assertSame(sent.getAllValues().get(0), sent.getAllValues().get(1));
  }

  @Test
  public void testFactoryBuildsLimelightsOfTheModel() {
    MonocularCameraIO io =
        MonocularCameraIOLimelight.factory(LimelightModel.SYSTEMCORE_USB).create(CONFIG);
    assertInstanceOf(MonocularCameraIOLimelight.class, io);
    assertFalse(io.capabilities().internalIMU(), "built as a SystemCore USB camera");
  }
}
