package edu.wpi.team190.gompeilib.io.camera.monocular.inputs;

import static org.junit.jupiter.api.Assertions.*;
import static org.wpilib.units.Units.*;

import org.junit.jupiter.api.Test;
import org.littletonrobotics.junction.LogTable;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;

public class MonocularCameraTelemetryTest {
  @Test
  public void testIntrinsicsRoundTripThroughTheLog() {
    MonocularCameraIntrinsicsAutoLogged logged = new MonocularCameraIntrinsicsAutoLogged();
    logged.cameraMatrix = new CameraMatrix(800, 810, 640, 360, 0);
    logged.lensModel = LensModel.FISHEYE;
    logged.openCVDistortion =
        OpenCVDistortion.fromCoefficients(new double[] {0.1, -0.2, 0.003, 0.004, 0.05});
    logged.fisheyeDistortion = new FisheyeDistortion(0.1, 0.2, 0.3, 0.4);
    logged.exposure = Milliseconds.of(4.0);
    logged.gain = 12.0;

    LogTable table = new LogTable(0);
    logged.toLog(table);
    assertTrue(
        table.getAll(false).keySet().contains("/CameraMatrix"),
        "keys: " + table.getAll(false).keySet());

    MonocularCameraIntrinsicsAutoLogged replayed = new MonocularCameraIntrinsicsAutoLogged();
    replayed.fromLog(table);
    assertEquals(logged.cameraMatrix, replayed.cameraMatrix);
    assertEquals(logged.lensModel, replayed.lensModel);
    assertEquals(logged.openCVDistortion, replayed.openCVDistortion);
    assertEquals(logged.fisheyeDistortion, replayed.fisheyeDistortion);
    assertEquals(4.0, replayed.exposure.in(Milliseconds), 1e-9);
    assertEquals(12.0, replayed.gain);
  }

  @Test
  public void testStatusRoundTripsThroughTheLog() {
    MonocularCameraStatusAutoLogged logged = new MonocularCameraStatusAutoLogged();
    logged.connected = true;
    logged.frameDecodeStatus = FrameDecodeStatus.STALE;
    logged.frameIndex = 1234;
    logged.frameTimestamp = Seconds.of(12.5);

    LogTable table = new LogTable(0);
    logged.toLog(table);
    MonocularCameraStatusAutoLogged replayed = new MonocularCameraStatusAutoLogged();
    replayed.fromLog(table);

    assertTrue(replayed.connected);
    assertEquals(FrameDecodeStatus.STALE, replayed.frameDecodeStatus);
    assertEquals(1234, replayed.frameIndex);
    assertEquals(12.5, replayed.frameTimestamp.in(Seconds), 1e-9);
  }

  @Test
  public void testFramesRoundTripThroughTheLog() {
    TargetCorners corners =
        new TargetCorners(
            new Translation2d(1, 2),
            new Translation2d(3, 4),
            new Translation2d(5, 6),
            new Translation2d(7, 8));
    Pose3d pose = new Pose3d(4, 2, 0.5, new Rotation3d(0, 0, 1));
    MonocularCameraObservations observed =
        new MonocularCameraObservations(
            new FrameObservation[] {
              new FrameObservation(1, 9.98, 0.02, 0, PipelineType.FIDUCIAL, true, pose),
              new FrameObservation(2, 10.0, 0.02, 1, PipelineType.OBJECT_DETECTION, false, pose)
            },
            new FiducialObservation[] {
              new FiducialObservation(
                  1,
                  9.98,
                  7,
                  4,
                  -1,
                  0.5,
                  0.12,
                  new Transform3d(new Translation3d(3, -0.5, -0.25), Rotation3d.ZERO),
                  Transform3d.ZERO,
                  3.05,
                  corners,
                  0.4,
                  2.5)
            },
            new PoseObservation[] {
              new PoseObservation(
                  1, 9.98, PoseSolver.MULTI_TAG, pose, 2, 3.2, 0.8, 1.5, 0, 0, 0.1, 0.2, 5)
            },
            new DetectionObservation[] {
              new DetectionObservation(2, 10.0, 2, 0.9, -6, 2, 3, 14, corners)
            },
            new String[] {"fuel"});
    MonocularCameraFramesAutoLogged logged = new MonocularCameraFramesAutoLogged();
    logged.set(observed);

    LogTable table = new LogTable(0);
    logged.toLog(table);
    MonocularCameraFramesAutoLogged replayed = new MonocularCameraFramesAutoLogged();
    replayed.fromLog(table);

    MonocularCameraObservations read = replayed.get();
    assertArrayEquals(observed.frames(), read.frames());
    assertArrayEquals(observed.fiducials(), read.fiducials());
    assertArrayEquals(observed.poses(), read.poses());
    assertArrayEquals(observed.detections(), read.detections());
    assertArrayEquals(observed.detectionClassNames(), read.detectionClassNames());
  }

  @Test
  public void testPipelineRoundTripsThroughTheLog() {
    MonocularCameraPipelineAutoLogged logged = new MonocularCameraPipelineAutoLogged();
    logged.pipelineIndex = 2;
    logged.pipelineType = PipelineType.OBJECT_DETECTION;
    logged.pipelineOverrideState = PipelineOverrideState.ACTIVE;
    logged.sharedFieldMapState = SharedFieldMapState.PARSE_ERROR;
    logged.frameRateLimit = 30;

    LogTable table = new LogTable(0);
    logged.toLog(table);
    MonocularCameraPipelineAutoLogged replayed = new MonocularCameraPipelineAutoLogged();
    replayed.fromLog(table);

    assertEquals(2, replayed.pipelineIndex);
    assertEquals(PipelineType.OBJECT_DETECTION, replayed.pipelineType);
    assertEquals(PipelineOverrideState.ACTIVE, replayed.pipelineOverrideState);
    assertEquals(SharedFieldMapState.PARSE_ERROR, replayed.sharedFieldMapState);
    assertEquals(30, replayed.frameRateLimit);
  }

  @Test
  public void testTimingAndIdentityRoundTripThroughTheLog() {
    MonocularCameraTimingAutoLogged timing = new MonocularCameraTimingAutoLogged();
    timing.captureFPS = 60.0;
    timing.processingFPS = 45.0;
    timing.captureLatency = Milliseconds.of(8.0);
    timing.processingLatency = Milliseconds.of(15.0);
    MonocularCameraIdentityAutoLogged identity = new MonocularCameraIdentityAutoLogged();
    identity.coprocessorName = "limelight-front";

    LogTable table = new LogTable(0);
    timing.toLog(table);
    identity.toLog(table);
    MonocularCameraTimingAutoLogged replayedTiming = new MonocularCameraTimingAutoLogged();
    replayedTiming.fromLog(table);
    MonocularCameraIdentityAutoLogged replayedIdentity = new MonocularCameraIdentityAutoLogged();
    replayedIdentity.fromLog(table);

    assertEquals(60.0, replayedTiming.captureFPS);
    assertEquals(45.0, replayedTiming.processingFPS);
    assertEquals(8.0, replayedTiming.captureLatency.in(Milliseconds), 1e-9);
    assertEquals(15.0, replayedTiming.processingLatency.in(Milliseconds), 1e-9);
    assertEquals("limelight-front", replayedIdentity.coprocessorName);
  }

  @Test
  public void testImuDefaultsLogWithoutAnyField() {
    // Every measure needs a default: AdvantageKit can't log a null one
    MonocularCameraIMUAutoLogged logged = new MonocularCameraIMUAutoLogged();
    LogTable table = new LogTable(0);
    assertDoesNotThrow(() -> logged.toLog(table));

    logged.robotYaw = Degrees.of(90.0);
    logged.toLog(table);
    MonocularCameraIMUAutoLogged replayed = new MonocularCameraIMUAutoLogged();
    replayed.fromLog(table);
    assertEquals(90.0, replayed.robotYaw.in(Degrees), 1e-9);
  }

  @Test
  public void testContainerHoldsEveryGroup() {
    MonocularCameraTelemetry telemetry = new MonocularCameraTelemetry();
    assertNotNull(telemetry.status);
    assertNotNull(telemetry.frames);
    assertNotNull(telemetry.pipeline);
    assertNotNull(telemetry.timing);
    assertNotNull(telemetry.identity);
    assertNotNull(telemetry.intrinsics);
    assertNotNull(telemetry.imu);
    assertNotNull(telemetry.rewind);
  }
}
