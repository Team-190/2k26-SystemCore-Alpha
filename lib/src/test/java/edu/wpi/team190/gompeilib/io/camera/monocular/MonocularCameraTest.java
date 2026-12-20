package edu.wpi.team190.gompeilib.io.camera.monocular;

import static org.junit.jupiter.api.Assertions.*;
import static org.wpilib.units.Units.*;
import static org.wpilib.units.Units.Seconds;

import edu.wpi.team190.gompeilib.GompeiLibTestBase;
import edu.wpi.team190.gompeilib.io.camera.monocular.config.CameraMount;
import edu.wpi.team190.gompeilib.io.camera.monocular.config.CameraPipeline;
import edu.wpi.team190.gompeilib.io.camera.monocular.config.MonocularCameraConfig;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.DetectionObservation;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.FiducialObservation;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.FrameObservation;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.InternalIMUMode;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.MonocularCameraObservations;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.MonocularCameraTelemetry;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.PipelineType;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.PoseObservation;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.PoseSolver;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.TargetCorners;
import edu.wpi.team190.gompeilib.io.camera.monocular.interfaces.FrameDecoder;
import edu.wpi.team190.gompeilib.io.camera.monocular.interfaces.MonocularCameraCapabilities;
import edu.wpi.team190.gompeilib.io.camera.monocular.interfaces.MonocularCameraIO;
import edu.wpi.team190.gompeilib.io.camera.monocular.outputs.MonocularCameraRequest;
import edu.wpi.team190.gompeilib.io.camera.monocular.outputs.MonocularCameraRequest.SetIMUAssistAlpha;
import edu.wpi.team190.gompeilib.io.camera.monocular.outputs.MonocularCameraRequest.SetIMUMode;
import edu.wpi.team190.gompeilib.io.camera.monocular.outputs.MonocularCameraRequest.SetRewindEnabled;
import edu.wpi.team190.gompeilib.io.camera.monocular.outputs.MonocularCameraRequest.SetThrottle;
import edu.wpi.team190.gompeilib.io.camera.monocular.outputs.MonocularCameraRequest.TriggerRewindCapture;
import edu.wpi.team190.gompeilib.robot.RobotMode;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Nested;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;

public class MonocularCameraTest extends GompeiLibTestBase {
  private static final CameraMount FIXED = new CameraMount.Fixed(Pose3d.ZERO);

  private static final CameraPipeline TAGS =
      new CameraPipeline.Stored("tags", 0, PipelineType.FIDUCIAL);
  private static final CameraPipeline NOTES =
      new CameraPipeline.Stored("notes", 1, PipelineType.OBJECT_DETECTION);
  private static final CameraPipeline DEPLOYED_NOTES =
      new CameraPipeline.Deployed("notes", 1, PipelineType.OBJECT_DETECTION, "notes.vpr", "{}");

  /**
   * Each fake frame is {@code {frameIndex, pipelineIndex, overrideActive}}; fiducial pipelines see
   * one tag, others one detection.
   */
  private static final FrameDecoder DECODER =
      (raw, robotToCamera, pipelines) -> {
        List<FrameObservation> frames = new ArrayList<>();
        List<FiducialObservation> fiducials = new ArrayList<>();
        List<DetectionObservation> detections = new ArrayList<>();
        List<String> names = new ArrayList<>();
        for (byte[] frame : raw.frames) {
          int pipelineIndex = frame[1];
          PipelineType type =
              pipelineIndex == 0 ? PipelineType.FIDUCIAL : PipelineType.OBJECT_DETECTION;
          frames.add(
              new FrameObservation(
                  frame[0], 0, 0, pipelineIndex, type, frame[2] != 0, robotToCamera));
          if (type == PipelineType.FIDUCIAL) {
            fiducials.add(
                new FiducialObservation(
                    frame[0],
                    0,
                    4,
                    0,
                    0,
                    0,
                    0,
                    Transform3d.ZERO,
                    Transform3d.ZERO,
                    0,
                    TargetCorners.NONE,
                    0,
                    0));
          } else {
            detections.add(
                new DetectionObservation(frame[0], 0, 0, 0.9, 0, 0, 0, -1, TargetCorners.NONE));
            names.add("note");
          }
        }
        return new MonocularCameraObservations(
            frames.toArray(FrameObservation[]::new),
            fiducials.toArray(FiducialObservation[]::new),
            new PoseObservation[0],
            detections.toArray(DetectionObservation[]::new),
            names.toArray(String[]::new));
      };

  private static class FakeIO implements MonocularCameraIO {
    final boolean deployable;
    final List<CameraPipeline> selected = new ArrayList<>();
    final List<MonocularCameraRequest> requests = new ArrayList<>();
    byte[][] next = new byte[0][];
    Pose3d pose = null;

    FakeIO(boolean deployable) {
      this.deployable = deployable;
    }

    @Override
    public void updateInputs(MonocularCameraTelemetry telemetry) {
      telemetry.status.frames = next;
      telemetry.status.receiveTimestamps = new double[next.length];
      telemetry.status.pipelineIndices = new int[next.length];
      next = new byte[0][];
    }

    @Override
    public boolean isConnected() {
      return true;
    }

    @Override
    public FrameDecoder decoder() {
      return DECODER;
    }

    @Override
    public MonocularCameraCapabilities capabilities() {
      return new MonocularCameraCapabilities(deployable, false, false, false);
    }

    @Override
    public void setControl(MonocularCameraRequest request) {
      requests.add(request);
      if (request instanceof MonocularCameraRequest.SetPipeline setPipeline) {
        selected.add(setPipeline.pipeline());
      }
    }

    @Override
    public void setPose(Pose3d pose) {
      this.pose = pose;
    }
  }

  private static byte[] frame(int frameIndex, int pipelineIndex, boolean override) {
    return new byte[] {(byte) frameIndex, (byte) pipelineIndex, (byte) (override ? 1 : 0)};
  }

  @Test
  public void testFirstPipelineIsSelectedAtStartup() {
    FakeIO io = new FakeIO(false);
    Pose3d robotToCamera = new Pose3d(0.3, 0, 0.5, org.wpilib.math.geometry.Rotation3d.ZERO);
    MonocularCamera camera =
        Cameras.create(io, new CameraMount.Fixed(robotToCamera), List.of(TAGS, NOTES));
    assertEquals(List.of(TAGS), io.selected);
    assertEquals(TAGS, camera.getActivePipeline());
    assertEquals(robotToCamera, io.pose);
    assertTrue(camera.isPipelineSwitchPending());
  }

  @Test
  public void testBadPipelineListsFailAtConstruction() {
    FakeIO io = new FakeIO(false);
    assertThrows(IllegalArgumentException.class, () -> Cameras.create(io, FIXED, List.of()));
    assertThrows(
        IllegalArgumentException.class,
        () ->
            Cameras.create(
                io,
                FIXED,
                List.of(TAGS, new CameraPipeline.Stored("tags", 2, PipelineType.FIDUCIAL))));
    assertThrows(
        IllegalArgumentException.class,
        () ->
            Cameras.create(
                io,
                FIXED,
                List.of(TAGS, new CameraPipeline.Stored("other", 0, PipelineType.FIDUCIAL))));
    assertThrows(
        IllegalArgumentException.class,
        () -> Cameras.create(io, FIXED, List.of(TAGS, DEPLOYED_NOTES)));
    assertDoesNotThrow(
        () -> Cameras.create(new FakeIO(true), FIXED, List.of(TAGS, DEPLOYED_NOTES)));
  }

  @Test
  public void testOldPipelineFramesAreDroppedDuringASwitch() {
    FakeIO io = new FakeIO(false);
    MonocularCamera camera = Cameras.create(io, FIXED, List.of(TAGS, NOTES));

    io.next = new byte[][] {frame(1, 0, false)};
    camera.periodic("Camera");
    assertEquals(1, camera.getObservations().fiducials().length);
    assertFalse(camera.isPipelineSwitchPending());

    camera.setPipeline("notes");
    assertEquals(NOTES, io.selected.get(1));
    assertTrue(camera.isPipelineSwitchPending());
    assertEquals(MonocularCameraObservations.EMPTY, camera.getObservations());

    // The camera is still sending tag frames
    io.next = new byte[][] {frame(2, 0, false), frame(3, 0, false)};
    camera.periodic("Camera");
    assertEquals(0, camera.getObservations().frames().length);
    assertEquals(0, camera.getObservations().fiducials().length);
    assertTrue(camera.isPipelineSwitchPending());

    // The switch lands mid-cycle
    io.next = new byte[][] {frame(4, 0, false), frame(5, 1, false)};
    camera.periodic("Camera");
    assertEquals(1, camera.getObservations().frames().length);
    assertEquals(5, camera.getObservations().frames()[0].frameIndex());
    assertEquals(0, camera.getObservations().fiducials().length);
    assertEquals(1, camera.getObservations().detections().length);
    assertArrayEquals(new String[] {"note"}, camera.getObservations().detectionClassNames());
    assertFalse(camera.isPipelineSwitchPending());
  }

  @Test
  public void testDeployedPipelineWaitsForTheOverride() {
    FakeIO io = new FakeIO(true);
    MonocularCamera camera = Cameras.create(io, FIXED, List.of(TAGS, DEPLOYED_NOTES));
    camera.setPipeline(DEPLOYED_NOTES);

    // Slot 1 is selected, but still running its stored contents
    io.next = new byte[][] {frame(1, 1, false)};
    camera.periodic("Camera");
    assertEquals(0, camera.getObservations().detections().length);
    assertTrue(camera.isPipelineSwitchPending());

    io.next = new byte[][] {frame(2, 1, true)};
    camera.periodic("Camera");
    assertEquals(1, camera.getObservations().detections().length);
    assertFalse(camera.isPipelineSwitchPending());

    // Back to a stored pipeline: frames still running the override are dropped
    camera.setPipeline(TAGS);
    io.next = new byte[][] {frame(3, 1, true), frame(4, 0, false)};
    camera.periodic("Camera");
    assertEquals(1, camera.getObservations().fiducials().length);
    assertEquals(4, camera.getObservations().fiducials()[0].frameIndex());
  }

  @Test
  public void testReselectingThePipelineSendsNothing() {
    FakeIO io = new FakeIO(false);
    MonocularCamera camera = Cameras.create(io, FIXED, List.of(TAGS, NOTES));
    camera.setPipeline(TAGS);
    assertEquals(1, io.selected.size());
    assertThrows(IllegalArgumentException.class, () -> camera.setPipeline("missing"));
    assertThrows(
        IllegalArgumentException.class,
        () -> camera.setPipeline(new CameraPipeline.Stored("x", 5, PipelineType.COLOR)));
  }

  @Test
  public void testGettersReportTheCamera() {
    FakeIO io = new FakeIO(false);
    MonocularCamera camera = Cameras.create(io, FIXED, List.of(TAGS, NOTES));
    camera.periodic("Camera");

    assertEquals(List.of(TAGS, NOTES), camera.getPipelines());
    assertSame(FIXED, camera.getMount());
    assertSame(io, camera.io());
    assertEquals(camera.getTelemetry().status.connected, camera.isConnected());
  }

  @Test
  public void testPipelineRequestsGoThroughTheCamera() {
    FakeIO io = new FakeIO(false);
    MonocularCamera camera = Cameras.create(io, FIXED, List.of(TAGS, NOTES));

    camera.setControl(new MonocularCameraRequest.SetPipeline(NOTES));
    assertEquals(NOTES, io.selected.get(io.selected.size() - 1));
    assertTrue(camera.isPipelineSwitchPending(), "the camera tracks the switch");

    camera.setControl(new SetThrottle(5));
    assertEquals(new SetThrottle(5), io.requests.get(io.requests.size() - 1));
  }

  @Test
  public void testOnlyTheSelectedPipelinesPosesAreKept() {
    PoseObservation tagsPose =
        new PoseObservation(1, 0, PoseSolver.MULTI_TAG, Pose3d.ZERO, 2, 3, 1, 1, 0, 0, 0, 0, 0);
    PoseObservation otherPose =
        new PoseObservation(2, 0, PoseSolver.MULTI_TAG, Pose3d.ZERO, 2, 3, 1, 1, 0, 0, 0, 0, 0);
    MonocularCameraObservations decoded =
        new MonocularCameraObservations(
            new FrameObservation[] {
              new FrameObservation(1, 0, 0, 0, PipelineType.FIDUCIAL, false, Pose3d.ZERO),
              new FrameObservation(2, 0, 0, 1, PipelineType.OBJECT_DETECTION, false, Pose3d.ZERO)
            },
            new FiducialObservation[0],
            new PoseObservation[] {tagsPose, otherPose},
            new DetectionObservation[0],
            new String[0]);

    assertArrayEquals(
        new PoseObservation[] {tagsPose}, MonocularCamera.fromPipeline(decoded, TAGS).poses());
  }

  /** Tests moved from MonocularCameraLifecycleTest, which had no main class of its own */
  @Nested
  class Lifecycle {
    private static final MonocularCameraCapabilities ALL =
        new MonocularCameraCapabilities(true, true, true, true);
    private static final FrameDecoder NOTHING =
        (status, robotToCamera, pipelines) -> MonocularCameraObservations.EMPTY;

    private double now = 0.0;
    private boolean enabled = false;

    /** Records every request but pipeline switches */
    private static class RecordingIO implements MonocularCameraIO {
      final MonocularCameraCapabilities capabilities;
      final List<MonocularCameraRequest> requests = new ArrayList<>();

      RecordingIO(MonocularCameraCapabilities capabilities) {
        this.capabilities = capabilities;
      }

      @Override
      public void setControl(MonocularCameraRequest request) {
        if (!(request instanceof MonocularCameraRequest.SetPipeline)) {
          requests.add(request);
        }
      }

      @Override
      public FrameDecoder decoder() {
        return NOTHING;
      }

      @Override
      public MonocularCameraCapabilities capabilities() {
        return capabilities;
      }

      @Override
      public boolean isConnected() {
        return true;
      }

      List<MonocularCameraRequest> drain() {
        List<MonocularCameraRequest> drained = List.copyOf(requests);
        requests.clear();
        return drained;
      }
    }

    private MonocularCamera camera(RecordingIO io, boolean rewind) {
      MonocularCameraConfig config =
          MonocularCameraConfig.builder()
              .withName("test")
              .withMount(new CameraMount.Fixed(Pose3d.ZERO))
              .withPipelines(List.of(new CameraPipeline.Stored("tags", 0, PipelineType.FIDUCIAL)))
              .withRewindEnabled(rewind)
              .build();
      return new MonocularCamera(config, io, () -> now, () -> enabled);
    }

    private void step(MonocularCamera camera, double toSeconds) {
      now = toSeconds;
      camera.periodic("Vision/Lifecycle");
    }

    private static double clipSeconds(MonocularCameraRequest request) {
      return ((TriggerRewindCapture) request).duration().in(Seconds);
    }

    @Test
    public void testFollowsEnableStateAndSavesEachEnabledPeriod() {
      RecordingIO io = new RecordingIO(ALL);
      MonocularCamera camera = camera(io, true);
      assertEquals(
          List.of(
              new SetRewindEnabled(true),
              new SetIMUMode(InternalIMUMode.EXTERNAL_SEED_INTERNAL),
              new SetIMUAssistAlpha(0.001),
              new SetThrottle(190)),
          io.drain());

      step(camera, 1.0);
      assertEquals(List.of(), io.drain(), "nothing changes while disabled");

      enabled = true;
      step(camera, 10.0);
      assertEquals(
          List.of(
              new SetIMUMode(InternalIMUMode.INTERNAL_EXTERNAL_ASSIST),
              new SetIMUAssistAlpha(0.001),
              new SetThrottle(0)),
          io.drain());

      step(camera, 174.0);
      assertEquals(List.of(), io.drain(), "no clip before 165 s");
      step(camera, 175.0);
      List<MonocularCameraRequest> clip = io.drain();
      assertEquals(1, clip.size());
      assertEquals(165.0, clipSeconds(clip.get(0)), 1e-9);

      enabled = false;
      step(camera, 210.0);
      List<MonocularCameraRequest> onDisable = io.drain();
      assertEquals(35.0, clipSeconds(onDisable.get(0)), 1e-9, "the rest of the enabled period");
      assertEquals(
          List.of(
              new SetIMUMode(InternalIMUMode.EXTERNAL_SEED_INTERNAL),
              new SetIMUAssistAlpha(0.001),
              new SetThrottle(190)),
          onDisable.subList(1, onDisable.size()));
    }

    @Test
    public void testSendsNothingTheCameraCantRun() {
      RecordingIO io = new RecordingIO(MonocularCameraCapabilities.NONE);
      MonocularCamera camera = camera(io, true);
      enabled = true;
      step(camera, 1.0);
      step(camera, 400.0);
      enabled = false;
      step(camera, 500.0);
      assertEquals(List.of(), io.drain());
    }

    @Test
    public void testThrottleOnlyCameraStillThrottles() {
      // A Limelight without an IMU or rewind, such as a SystemCore USB camera
      RecordingIO io = new RecordingIO(new MonocularCameraCapabilities(true, false, false, true));
      MonocularCamera camera = camera(io, true);
      assertEquals(List.of(new SetThrottle(190)), io.drain());
      enabled = true;
      step(camera, 1.0);
      step(camera, 400.0);
      assertEquals(List.of(new SetThrottle(0)), io.drain());
    }

    @Test
    public void testRewindOffSavesNoClips() {
      RecordingIO io = new RecordingIO(ALL);
      MonocularCamera camera = camera(io, false);
      assertEquals(new SetRewindEnabled(false), io.drain().get(0));
      enabled = true;
      step(camera, 1.0);
      step(camera, 400.0);
      enabled = false;
      step(camera, 500.0);
      assertTrue(io.requests.stream().noneMatch(r -> r instanceof TriggerRewindCapture));
    }

    @Test
    public void testTuningLeavesTheDisabledCameraUnthrottled() {
      reinitGompeiLib(RobotMode.SIM, true, 0.02);
      RecordingIO io = new RecordingIO(ALL);
      camera(io, false);
      assertEquals(new SetThrottle(0), io.drain().get(3), "full rate so tuning sees every frame");
    }
  }

  /** Tests moved from MonocularCameraMountTest, which had no main class of its own */
  @Nested
  class Mount {
    private static final List<CameraPipeline> PIPELINES =
        List.of(new CameraPipeline.Stored("tags", 0, PipelineType.FIDUCIAL));

    /** A turret at the robot's center, with the lens 0.2 m out from its axis and 0.5 m up */
    private static final Transform3d ROBOT_TO_AXIS = Transform3d.ZERO;

    private static final Transform3d AXIS_TO_LENS =
        new Transform3d(new Translation3d(0.2, 0, 0.5), Rotation3d.ZERO);

    private double turretDegrees = 0;
    private double turretRadiansPerSecond = 0;
    private double now = 0;

    private CameraMount turret() {
      return CameraMount.turret(
          ROBOT_TO_AXIS,
          AXIS_TO_LENS,
          () -> Degrees.of(turretDegrees),
          () -> RadiansPerSecond.of(turretRadiansPerSecond));
    }

    /** A camera whose frames are queued by the test, as (capture time, reported robot pose) */
    private static class FakeIO implements MonocularCameraIO {
      final List<Pose3d> posesSet = new ArrayList<>();
      final List<double[]> orientations = new ArrayList<>();
      final List<FrameObservation> nextFrames = new ArrayList<>();
      final List<PoseObservation> nextPoses = new ArrayList<>();

      void queue(long frameIndex, double captureSeconds, Pose3d reportedRobotPose) {
        nextFrames.add(
            new FrameObservation(
                frameIndex, captureSeconds, 0, 0, PipelineType.FIDUCIAL, false, Pose3d.ZERO));
        nextPoses.add(
            new PoseObservation(
                frameIndex,
                captureSeconds,
                PoseSolver.MULTI_TAG,
                reportedRobotPose,
                2,
                0,
                0,
                0,
                0,
                0,
                0,
                0,
                0));
      }

      @Override
      public void updateInputs(MonocularCameraTelemetry telemetry) {}

      @Override
      public boolean isConnected() {
        return true;
      }

      @Override
      public FrameDecoder decoder() {
        return (raw, robotToCamera, pipelines) -> {
          List<FrameObservation> frames = new ArrayList<>();
          for (FrameObservation frame : nextFrames) {
            frames.add(frame.withRobotToCamera(robotToCamera));
          }
          MonocularCameraObservations observations =
              new MonocularCameraObservations(
                  frames.toArray(FrameObservation[]::new),
                  new edu.wpi.team190.gompeilib.io.camera.monocular.inputs.FiducialObservation[0],
                  nextPoses.toArray(PoseObservation[]::new),
                  new edu.wpi.team190.gompeilib.io.camera.monocular.inputs.DetectionObservation[0],
                  new String[0]);
          nextFrames.clear();
          nextPoses.clear();
          return observations;
        };
      }

      @Override
      public void setControl(MonocularCameraRequest request) {}

      @Override
      public void setPose(Pose3d pose) {
        posesSet.add(pose);
      }

      @Override
      public void setRobotOrientation(Angle yaw, AngularVelocity yawRate) {
        orientations.add(new double[] {yaw.in(Degrees), yawRate.in(RadiansPerSecond)});
      }
    }

    /** What a camera solving against the nominal pose reports when it truly sits elsewhere */
    private static Pose3d reportedBy(Pose3d trueRobot, Pose3d trueCamera, Pose3d nominal) {
      Pose3d fieldToCamera = trueRobot.transformBy(new Transform3d(Pose3d.ZERO, trueCamera));
      return fieldToCamera.transformBy(new Transform3d(Pose3d.ZERO, nominal).inverse());
    }

    private static void assertPoseNear(Pose3d expected, Pose3d actual) {
      assertEquals(expected.getX(), actual.getX(), 1e-9, "x");
      assertEquals(expected.getY(), actual.getY(), 1e-9, "y");
      assertEquals(expected.getZ(), actual.getZ(), 1e-9, "z");
      assertEquals(
          0, actual.getRotation().relativeTo(expected.getRotation()).getAngle(), 1e-9, "angle");
    }

    @Test
    public void testTurretPosesMatchTheOldMath() {
      CameraMount mount = turret();
      assertEquals(new Pose3d(0.2, 0, 0.5, Rotation3d.ZERO), mount.nominal());
      turretDegrees = 90;
      assertPoseNear(new Pose3d(0, 0.2, 0.5, new Rotation3d(0, 0, Math.PI / 2)), mount.current());
    }

    @Test
    public void testDeviceIsToldOnlyTheNominalPoseOnce() {
      FakeIO io = new FakeIO();
      MonocularCamera camera = Cameras.create(io, turret(), PIPELINES, () -> now);
      turretDegrees = 45;
      camera.periodic("Camera");
      turretDegrees = 90;
      camera.periodic("Camera");
      assertEquals(List.of(new Pose3d(0.2, 0, 0.5, Rotation3d.ZERO)), io.posesSet);
      assertPoseNear(
          new Pose3d(0, 0.2, 0.5, new Rotation3d(0, 0, Math.PI / 2)), camera.getRobotToCamera());
    }

    @Test
    public void testPoseIsCorrectedForTheTurretAtCapture() {
      FakeIO io = new FakeIO();
      CameraMount mount = turret();
      MonocularCamera camera = Cameras.create(io, mount, PIPELINES, () -> now);
      Pose3d trueRobot = new Pose3d(5, 3, 0, new Rotation3d(0, 0, 0.3));

      // Turret swings from 0° at t=1 to 90° at t=2; the frame was captured at t=1.5, at 45°
      now = 1.0;
      turretDegrees = 0;
      camera.periodic("Camera");
      now = 2.0;
      turretDegrees = 90;
      Pose3d cameraAtCapture =
          new Pose3d(
              0.2 * Math.cos(Math.PI / 4),
              0.2 * Math.sin(Math.PI / 4),
              0.5,
              new Rotation3d(0, 0, Math.PI / 4));
      io.queue(7, 1.5, reportedBy(trueRobot, cameraAtCapture, mount.nominal()));
      camera.periodic("Camera");

      MonocularCameraObservations observations = camera.getObservations();
      assertPoseNear(cameraAtCapture, observations.frames()[0].robotToCamera());
      assertPoseNear(trueRobot, observations.poses()[0].robotPose());
    }

    @Test
    public void testFixedMountLeavesPosesAlone() {
      FakeIO io = new FakeIO();
      Pose3d robotToCamera = new Pose3d(0.3, 0.1, 0.4, new Rotation3d(0, -0.2, 0.5));
      MonocularCamera camera =
          Cameras.create(io, new CameraMount.Fixed(robotToCamera), PIPELINES, () -> now);
      Pose3d reported = new Pose3d(2, 1, 0, new Rotation3d(0, 0, 1));
      io.queue(1, 0, reported);
      camera.periodic("Camera");
      assertEquals(reported, camera.getObservations().poses()[0].robotPose());
      assertEquals(robotToCamera, camera.getObservations().frames()[0].robotToCamera());
    }

    @Test
    public void testOrientationIncludesTheTurret() {
      FakeIO io = new FakeIO();
      MonocularCamera camera = Cameras.create(io, turret(), PIPELINES, () -> now);
      turretDegrees = 30;
      turretRadiansPerSecond = 1.0;
      camera.setRobotOrientation(Degrees.of(10), RadiansPerSecond.of(0.5));
      assertEquals(40.0, io.orientations.get(0)[0], 1e-9);
      assertEquals(1.5, io.orientations.get(0)[1], 1e-9);

      FakeIO fixedIO = new FakeIO();
      Cameras.create(fixedIO, new CameraMount.Fixed(Pose3d.ZERO), PIPELINES, () -> now)
          .setRobotOrientation(Degrees.of(10), RadiansPerSecond.of(0.5));
      assertEquals(10.0, fixedIO.orientations.get(0)[0], 1e-9);
      assertEquals(0.5, fixedIO.orientations.get(0)[1], 1e-9);
    }

    @Test
    public void testElevatorMountTranslatesOnly() {
      double[] height = {0.3};
      CameraMount elevator =
          new CameraMount.Moving(
              new Pose3d(0, 0, 0.3, Rotation3d.ZERO),
              () -> new Pose3d(0, 0, height[0], Rotation3d.ZERO));
      FakeIO io = new FakeIO();
      MonocularCamera camera = Cameras.create(io, elevator, PIPELINES, () -> now);
      Pose3d trueRobot = new Pose3d(4, 2, 0, Rotation3d.ZERO);
      height[0] = 1.1;
      io.queue(1, 0, reportedBy(trueRobot, elevator.current(), elevator.nominal()));
      camera.periodic("Camera");
      assertPoseNear(trueRobot, camera.getObservations().poses()[0].robotPose());

      camera.setRobotOrientation(Degrees.of(10), RadiansPerSecond.of(0.5));
      assertEquals(10.0, io.orientations.get(0)[0], 1e-9);
      assertEquals(0.5, io.orientations.get(0)[1], 1e-9);
    }
  }
}
