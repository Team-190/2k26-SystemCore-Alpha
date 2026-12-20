package edu.wpi.team190.gompeilib.io.camera.monocular;

import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.Seconds;

import edu.wpi.team190.gompeilib.GompeiLib;
import edu.wpi.team190.gompeilib.io.camera.monocular.config.CameraMount;
import edu.wpi.team190.gompeilib.io.camera.monocular.config.CameraPipeline;
import edu.wpi.team190.gompeilib.io.camera.monocular.config.MonocularCameraConfig;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.DetectionObservation;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.FiducialObservation;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.FrameObservation;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.InternalIMUMode;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.MonocularCameraObservations;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.MonocularCameraTelemetry;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.PoseObservation;
import edu.wpi.team190.gompeilib.io.camera.monocular.interfaces.MonocularCameraCapabilities;
import edu.wpi.team190.gompeilib.io.camera.monocular.interfaces.MonocularCameraIO;
import edu.wpi.team190.gompeilib.io.camera.monocular.interfaces.MonocularCameraIOFactory;
import edu.wpi.team190.gompeilib.io.camera.monocular.outputs.MonocularCameraRequest;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import java.util.Set;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleFunction;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.interpolation.TimeInterpolatableBuffer;
import org.wpilib.system.Timer;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;

/**
 * One camera: reads and logs its IO, decodes its frames into observations, and switches its
 * pipelines. Frames are decoded after logging, from the logged raw frames, so log replay decodes
 * them again with current code.
 *
 * <p>Observations only ever come from the pipeline last selected. While a switch is in flight, the
 * camera keeps sending frames from the old pipeline; those are dropped, so fiducial frames never
 * reach detection consumers or the other way round. A frame matches when its pipeline index is the
 * selected one's, and, for a {@link CameraPipeline.Deployed} pipeline, when the device reports the
 * deployed pipeline produced it.
 *
 * <p>A camera on a mechanism is told its {@link CameraMount#nominal} pose once and never again, so
 * frames never race a pose update. The mount is sampled every cycle; each frame is given the camera
 * pose at its capture time, and each robot pose is corrected for it. The robot orientation sent for
 * heading-constrained solves includes the mechanism's yaw.
 *
 * <p>The camera follows the robot's enable state, sending only what the device supports: while
 * disabled it throttles and seeds its internal IMU, and while enabled it processes every frame and
 * runs its IMU assisted. With {@link MonocularCameraConfig#rewindEnabled}, it saves a rewind clip
 * every {@link MonocularCameraConfig#rewindClipLength} while enabled, and one on disable covering
 * the rest, so each enabled period is on disk.
 */
public class MonocularCamera {
  private final MonocularCameraConfig config;
  private final MonocularCameraIO io;
  private final List<CameraPipeline> pipelines;
  private final MonocularCameraTelemetry telemetry = new MonocularCameraTelemetry();

  /** How long camera poses are kept, to resolve frames that arrive late */
  static final double CAMERA_POSE_HISTORY_SECONDS = 1.5;

  private final CameraMount mount;
  private final DoubleSupplier clockSeconds;
  private final TimeInterpolatableBuffer<Pose3d> cameraPoses =
      TimeInterpolatableBuffer.createBuffer(CAMERA_POSE_HISTORY_SECONDS);
  private Pose3d robotToCamera;
  private CameraPipeline activePipeline;
  private boolean pipelineSwitchPending = true;
  private MonocularCameraObservations observations = MonocularCameraObservations.EMPTY;

  private final MonocularCameraCapabilities capabilities;
  private final BooleanSupplier robotEnabled;
  private boolean wasEnabled = false;
  private double clipStartSeconds;
  private int rewindClipsTriggered = 0;

  /**
   * Builds a camera and switches it to its first pipeline.
   *
   * @param config the camera's config
   * @param factory how to build the camera's IO
   * @throws IllegalArgumentException if the config's pipelines are empty, repeat a name or an
   *     index, or hold a deployed pipeline the camera can't run
   */
  public MonocularCamera(MonocularCameraConfig config, MonocularCameraIOFactory factory) {
    this(config, factory.create(config), Timer::getTimestamp);
  }

  /**
   * Creates a camera around an IO already built, timed by the given clock.
   *
   * @param config the camera's config
   * @param io the camera's IO
   * @param clockSeconds the robot's clock, in the time base frames are stamped in
   */
  MonocularCamera(MonocularCameraConfig config, MonocularCameraIO io, DoubleSupplier clockSeconds) {
    this(config, io, clockSeconds, RobotState::isEnabled);
  }

  /**
   * Creates a camera around an IO already built, timed by the given clock, following the given
   * enable state.
   *
   * @param config the camera's config
   * @param io the camera's IO
   * @param clockSeconds the robot's clock, in the time base frames are stamped in
   * @param robotEnabled whether the robot is enabled
   */
  MonocularCamera(
      MonocularCameraConfig config,
      MonocularCameraIO io,
      DoubleSupplier clockSeconds,
      BooleanSupplier robotEnabled) {
    validate(io, config.pipelines);
    this.config = config;
    this.io = io;
    this.pipelines = List.copyOf(config.pipelines);
    this.mount = config.mount;
    this.clockSeconds = clockSeconds;
    this.robotToCamera = mount.current();
    // Told once; frames from a moving camera are corrected for where it really was
    io.setPose(mount.nominal());
    setPipeline(this.pipelines.get(0));

    this.capabilities = io.capabilities();
    this.robotEnabled = robotEnabled;
    this.clipStartSeconds = clockSeconds.getAsDouble();
    if (capabilities.rewind()) {
      io.setControl(new MonocularCameraRequest.SetRewindEnabled(config.rewindEnabled));
    }
    applyDisabledState();
  }

  private static void validate(MonocularCameraIO io, List<CameraPipeline> pipelines) {
    if (pipelines.isEmpty()) {
      throw new IllegalArgumentException("A camera needs at least one pipeline");
    }
    Set<String> names = new HashSet<>();
    Set<Integer> indices = new HashSet<>();
    for (CameraPipeline pipeline : pipelines) {
      if (!names.add(pipeline.name())) {
        throw new IllegalArgumentException("Two pipelines are named '" + pipeline.name() + "'");
      }
      // Frames name their pipeline only by index, so indices must be distinct to trace them
      if (!indices.add(pipeline.index())) {
        throw new IllegalArgumentException(
            "Two pipelines use index " + pipeline.index() + "; each needs its own slot");
      }
      if (pipeline instanceof CameraPipeline.Deployed && !io.capabilities().deployedPipelines()) {
        throw new IllegalArgumentException(
            "Pipeline '"
                + pipeline.name()
                + "' is deployed, but this camera can't run deployed pipelines");
      }
    }
  }

  /**
   * Reads the camera, logs it under {@code prefix}, and decodes its frames. Connection and raw
   * frames log at the root, and each telemetry group logs under its name, e.g. {@code
   * Vision/Front/Intrinsics}. Observations log as outputs under {@code Observations}.
   *
   * @param prefix the log prefix, e.g. {@code "Vision/FrontLeft"}
   */
  public void periodic(String prefix) {
    followEnableState();
    robotToCamera = mount.current();
    cameraPoses.addSample(clockSeconds.getAsDouble(), robotToCamera);

    io.updateInputs(telemetry);
    Logger.processInputs(prefix, telemetry.status);
    Logger.processInputs(prefix + "/Pipeline", telemetry.pipeline);
    Logger.processInputs(prefix + "/Timing", telemetry.timing);
    Logger.processInputs(prefix + "/Identity", telemetry.identity);
    Logger.processInputs(prefix + "/Intrinsics", telemetry.intrinsics);
    Logger.processInputs(prefix + "/IMU", telemetry.imu);
    Logger.processInputs(prefix + "/Rewind", telemetry.rewind);

    MonocularCameraObservations decoded =
        io.decoder().decode(telemetry.status, mount.nominal(), pipelines);
    observations =
        resolve(
            fromPipeline(decoded, activePipeline),
            mount.nominal(),
            timestamp -> cameraPoses.getSample(timestamp).orElse(robotToCamera));
    if (observations.frames().length > 0) {
      pipelineSwitchPending = false;
    }

    Logger.recordOutput(prefix + "/Observations/Frames", observations.frames());
    Logger.recordOutput(prefix + "/Observations/Fiducials", observations.fiducials());
    Logger.recordOutput(prefix + "/Observations/Poses", observations.poses());
    Logger.recordOutput(prefix + "/Observations/Detections", observations.detections());
    Logger.recordOutput(
        prefix + "/Observations/DetectionClassNames", observations.detectionClassNames());
    Logger.recordOutput(prefix + "/ActivePipeline", activePipeline.name());
    Logger.recordOutput(prefix + "/ActivePipelineType", activePipeline.type());
    Logger.recordOutput(prefix + "/PipelineSwitchPending", pipelineSwitchPending);
    Logger.recordOutput(prefix + "/RobotToCamera", robotToCamera);
    Logger.recordOutput(prefix + "/NominalRobotToCamera", mount.nominal());
    Logger.recordOutput(prefix + "/Enabled", wasEnabled);
    Logger.recordOutput(prefix + "/RewindClipsTriggered", rewindClipsTriggered);
  }

  /** Applies the enabled or disabled camera state on each edge, and saves rewind clips. */
  private void followEnableState() {
    boolean enabled = robotEnabled.getAsBoolean();
    double now = clockSeconds.getAsDouble();
    double clipLength = config.rewindClipLength.in(Seconds);
    if (enabled && !wasEnabled) {
      applyState(config.enabledIMUMode, 0);
      clipStartSeconds = now;
    } else if (enabled && now - clipStartSeconds >= clipLength) {
      saveRewindClip(clipLength);
      clipStartSeconds = now;
    } else if (!enabled && wasEnabled) {
      // The last clip of the enabled period covers only what the earlier clips didn't
      saveRewindClip(now - clipStartSeconds);
      applyDisabledState();
    }
    wasEnabled = enabled;
  }

  private void applyDisabledState() {
    applyState(config.disabledIMUMode, GompeiLib.isTuning() ? 0 : config.disabledThrottle);
  }

  private void applyState(InternalIMUMode imuMode, int throttle) {
    if (capabilities.internalIMU()) {
      io.setControl(new MonocularCameraRequest.SetIMUMode(imuMode));
      io.setControl(new MonocularCameraRequest.SetIMUAssistAlpha(config.imuAssistAlpha));
    }
    if (capabilities.throttle()) {
      io.setControl(new MonocularCameraRequest.SetThrottle(throttle));
    }
  }

  private void saveRewindClip(double lengthSeconds) {
    if (capabilities.rewind() && config.rewindEnabled) {
      io.setControl(new MonocularCameraRequest.TriggerRewindCapture(Seconds.of(lengthSeconds)));
      rewindClipsTriggered++;
    }
  }

  /**
   * Keeps only the observations from frames the given pipeline produced.
   *
   * @param decoded every decoded observation
   * @param pipeline the selected pipeline
   * @return the observations from that pipeline's frames
   */
  static MonocularCameraObservations fromPipeline(
      MonocularCameraObservations decoded, CameraPipeline pipeline) {
    boolean deployed = pipeline instanceof CameraPipeline.Deployed;
    Set<Long> kept = new HashSet<>();
    List<FrameObservation> frames = new ArrayList<>();
    for (FrameObservation frame : decoded.frames()) {
      if (frame.pipelineIndex() == pipeline.index() && frame.pipelineOverrideActive() == deployed) {
        kept.add(frame.frameIndex());
        frames.add(frame);
      }
    }
    if (frames.size() == decoded.frames().length) {
      return decoded;
    }

    List<FiducialObservation> fiducials = new ArrayList<>();
    for (FiducialObservation fiducial : decoded.fiducials()) {
      if (kept.contains(fiducial.frameIndex())) {
        fiducials.add(fiducial);
      }
    }
    List<PoseObservation> poses = new ArrayList<>();
    for (PoseObservation pose : decoded.poses()) {
      if (kept.contains(pose.frameIndex())) {
        poses.add(pose);
      }
    }
    List<DetectionObservation> detections = new ArrayList<>();
    List<String> classNames = new ArrayList<>();
    for (int i = 0; i < decoded.detections().length; i++) {
      if (kept.contains(decoded.detections()[i].frameIndex())) {
        detections.add(decoded.detections()[i]);
        classNames.add(decoded.detectionClassNames()[i]);
      }
    }
    return new MonocularCameraObservations(
        frames.toArray(FrameObservation[]::new),
        fiducials.toArray(FiducialObservation[]::new),
        poses.toArray(PoseObservation[]::new),
        detections.toArray(DetectionObservation[]::new),
        classNames.toArray(String[]::new));
  }

  /**
   * Switches to a pipeline. Observations stay empty until the camera sends a frame from it.
   *
   * @param pipeline one of this camera's pipelines
   * @throws IllegalArgumentException if the pipeline isn't one of this camera's
   */
  public void setPipeline(CameraPipeline pipeline) {
    if (!pipelines.contains(pipeline)) {
      throw new IllegalArgumentException(
          "Pipeline '" + pipeline.name() + "' isn't one of this camera's pipelines");
    }
    if (pipeline.equals(activePipeline)) {
      return;
    }
    io.setControl(new MonocularCameraRequest.SetPipeline(pipeline));
    activePipeline = pipeline;
    pipelineSwitchPending = true;
    observations = MonocularCameraObservations.EMPTY;
  }

  /**
   * Switches to a pipeline by name.
   *
   * @param name the pipeline's name
   * @throws IllegalArgumentException if no pipeline has that name
   */
  public void setPipeline(String name) {
    setPipeline(
        getPipeline(name)
            .orElseThrow(
                () -> new IllegalArgumentException("No pipeline is named '" + name + "'")));
  }

  /**
   * Finds a pipeline by name.
   *
   * @param name the pipeline's name
   * @return the pipeline, if this camera has one by that name
   */
  public Optional<CameraPipeline> getPipeline(String name) {
    return pipelines.stream().filter(pipeline -> pipeline.name().equals(name)).findFirst();
  }

  /**
   * Gets the camera's pipelines.
   *
   * @return the pipelines
   */
  public List<CameraPipeline> getPipelines() {
    return pipelines;
  }

  /**
   * Gets the pipeline last selected.
   *
   * @return the pipeline
   */
  public CameraPipeline getActivePipeline() {
    return activePipeline;
  }

  /**
   * Reports whether the camera has yet to send a frame from the pipeline last selected.
   *
   * @return whether a switch is in flight
   */
  public boolean isPipelineSwitchPending() {
    return pipelineSwitchPending;
  }

  /**
   * Gets what the active pipeline saw since the last {@link #periodic}, oldest first.
   *
   * @return the observations
   */
  public MonocularCameraObservations getObservations() {
    return observations;
  }

  /**
   * Gets the camera's telemetry as of the last {@link #periodic}.
   *
   * @return the telemetry
   */
  public MonocularCameraTelemetry getTelemetry() {
    return telemetry;
  }

  /**
   * Reports whether the camera is connected.
   *
   * @return whether it is connected, as of the last {@link #periodic}
   */
  public boolean isConnected() {
    return telemetry.status.connected;
  }

  /**
   * Gets where the camera sits, as of the last {@link #periodic}.
   *
   * @return the camera's pose in robot space
   */
  public Pose3d getRobotToCamera() {
    return robotToCamera;
  }

  /**
   * Gets the camera's mount.
   *
   * @return the mount
   */
  public CameraMount getMount() {
    return mount;
  }

  /**
   * Corrects observations solved against the nominal camera pose for where the camera really was.
   * Each frame gets the camera pose at its capture time, and each robot pose becomes {@code
   * reported ∘ nominal ∘ atCapture⁻¹}: the camera the device placed on the field, carried back to
   * the robot through the camera's true mounting.
   *
   * @param observations observations solved against {@code nominal}
   * @param nominal the pose the camera device was told
   * @param cameraPoseAt the camera's pose in robot space at a capture time
   * @return the corrected observations
   */
  static MonocularCameraObservations resolve(
      MonocularCameraObservations observations,
      Pose3d nominal,
      DoubleFunction<Pose3d> cameraPoseAt) {
    if (observations.frames().length == 0) {
      return observations;
    }
    Map<Long, Pose3d> atCapture = new HashMap<>();
    FrameObservation[] frames = new FrameObservation[observations.frames().length];
    for (int i = 0; i < frames.length; i++) {
      FrameObservation frame = observations.frames()[i];
      Pose3d pose = cameraPoseAt.apply(frame.timestampSeconds());
      atCapture.put(frame.frameIndex(), pose);
      frames[i] = frame.withRobotToCamera(pose);
    }
    Transform3d robotToNominal = new Transform3d(Pose3d.ZERO, nominal);
    PoseObservation[] poses = new PoseObservation[observations.poses().length];
    for (int i = 0; i < poses.length; i++) {
      PoseObservation pose = observations.poses()[i];
      Pose3d camera = atCapture.getOrDefault(pose.frameIndex(), nominal);
      poses[i] =
          camera.equals(nominal)
              ? pose
              : pose.withRobotPose(
                  pose.robotPose()
                      .transformBy(robotToNominal)
                      .transformBy(new Transform3d(Pose3d.ZERO, camera).inverse()));
    }
    return new MonocularCameraObservations(
        frames,
        observations.fiducials(),
        poses,
        observations.detections(),
        observations.detectionClassNames());
  }

  /**
   * Sends the robot's orientation, for cameras that localize with a known heading.
   *
   * @param yaw the robot's field-relative yaw
   * @param yawRate the robot's yaw rate
   */
  public void setRobotOrientation(Angle yaw, AngularVelocity yawRate) {
    // The device places its nominal camera on the field by this heading, so it gets the heading the
    // nominal camera would need to face where the real one does
    Pose3d current = mount.current();
    Angle yawOffset =
        Radians.of(
            current
                .getRotation()
                .toRotation2d()
                .minus(mount.nominal().getRotation().toRotation2d())
                .getRadians());
    io.setRobotOrientation(yaw.plus(yawOffset), yawRate.plus(mount.yawVelocity()));
  }

  /**
   * Sends a request to the camera. A {@link MonocularCameraRequest.SetPipeline} goes through {@link
   * #setPipeline(CameraPipeline)}, so the switch is tracked.
   *
   * @param request the request
   * @throws UnsupportedOperationException if the camera can't run the request
   */
  public void setControl(MonocularCameraRequest request) {
    if (request instanceof MonocularCameraRequest.SetPipeline setPipeline) {
      setPipeline(setPipeline.pipeline());
    } else {
      io.setControl(request);
    }
  }

  /**
   * Gets the camera's config.
   *
   * @return the config
   */
  public MonocularCameraConfig getConfig() {
    return config;
  }

  /**
   * Gets the IO.
   *
   * @return the IO
   */
  public MonocularCameraIO io() {
    return io;
  }
}
