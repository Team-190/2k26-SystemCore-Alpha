package edu.wpi.team190.gompeilib.io.camera.monocular.limelight;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.DegreesPerSecond;
import static org.wpilib.units.Units.MetersPerSecondPerSecond;
import static org.wpilib.units.Units.Microseconds;
import static org.wpilib.units.Units.Milliseconds;
import static org.wpilib.units.Units.Seconds;

import com.limelightvision.CameraIntrinsics;
import com.limelightvision.IMUData;
import com.limelightvision.Limelight;
import com.limelightvision.LimelightResults;
import com.limelightvision.PipelineConfiguration;
import com.limelightvision.RewindData;
import edu.wpi.team190.gompeilib.io.camera.coprocessor.limelight.CoprocessorIOLimelight;
import edu.wpi.team190.gompeilib.io.camera.monocular.config.CameraPipeline;
import edu.wpi.team190.gompeilib.io.camera.monocular.config.MonocularCameraConfig;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.CameraMatrix;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.InternalIMUMode;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.MonocularCameraIMUAutoLogged;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.MonocularCameraIdentityAutoLogged;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.MonocularCameraIntrinsicsAutoLogged;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.MonocularCameraPipelineAutoLogged;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.MonocularCameraRewindAutoLogged;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.MonocularCameraStatusAutoLogged;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.MonocularCameraTelemetry;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.MonocularCameraTimingAutoLogged;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.OpenCVDistortion;
import edu.wpi.team190.gompeilib.io.camera.monocular.interfaces.FrameDecoder;
import edu.wpi.team190.gompeilib.io.camera.monocular.interfaces.MonocularCameraCapabilities;
import edu.wpi.team190.gompeilib.io.camera.monocular.interfaces.MonocularCameraIO;
import edu.wpi.team190.gompeilib.io.camera.monocular.interfaces.MonocularCameraIOFactory;
import edu.wpi.team190.gompeilib.io.camera.monocular.outputs.MonocularCameraRequest;
import edu.wpi.team190.gompeilib.io.camera.monocular.outputs.TagDownscale;
import edu.wpi.team190.gompeilib.logging.Trace;
import java.util.HashMap;
import java.util.Map;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.networktables.TimestampedRaw;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;

/**
 * The camera half of a Limelight. A Limelight is a camera and a coprocessor in one: build both
 * halves under the same name, this one and a {@link CoprocessorIOLimelight}. Runs every {@link
 * MonocularCameraRequest} but frame rate limits, turning processing off, driver mode and processed
 * snapshots, which Limelight doesn't offer, and those its {@link LimelightModel} lacks hardware
 * for, such as LEDs or rewind. Deploys {@link CameraPipeline.Deployed} pipelines from the robot.
 */
public class MonocularCameraIOLimelight implements MonocularCameraIO {
  /** Decodes Limelight frames, live and in log replay. */
  public static final FrameDecoder DECODER = new LimelightFrameDecoder();

  /**
   * Builds Limelight cameras of one model.
   *
   * @param model the Limelight the cameras are; for a USB camera on SystemCore, {@link
   *     LimelightModel#SYSTEMCORE_USB}
   * @return the factory
   */
  public static MonocularCameraIOFactory factory(LimelightModel model) {
    return config -> new MonocularCameraIOLimelight(config, model);
  }

  /**
   * Builds replay cameras for logs a Limelight made.
   *
   * @param model the Limelight that made the log
   * @return the factory
   */
  public static MonocularCameraIOFactory replayFactory(LimelightModel model) {
    return MonocularCameraIO.replayFactory(DECODER, capabilitiesOf(model));
  }

  protected final Limelight limelight;
  protected final LimelightModel model;
  private final Map<String, PipelineConfiguration> configurations = new HashMap<>();

  /**
   * Creates the camera half of a Limelight.
   *
   * @param config the camera's config; its name is the Limelight's NetworkTables name, or {@link
   *     Limelight#SYSTEMCORE_USB0} and on for a USB camera on SystemCore
   * @param model the hardware the Limelight instance runs on
   */
  public MonocularCameraIOLimelight(MonocularCameraConfig config, LimelightModel model) {
    this(config, model, new Limelight(config.name));
  }

  /**
   * Creates the camera half of a Limelight already built.
   *
   * @param config the camera's config
   * @param model the hardware the Limelight instance runs on
   * @param limelight the Limelight
   */
  MonocularCameraIOLimelight(
      MonocularCameraConfig config, LimelightModel model, Limelight limelight) {
    this.limelight = limelight;
    this.model = model;
  }

  @Override
  public boolean isConnected() {
    return limelight.isConnected();
  }

  @Override
  public FrameDecoder decoder() {
    return DECODER;
  }

  @Override
  public MonocularCameraCapabilities capabilities() {
    return capabilitiesOf(model);
  }

  private static MonocularCameraCapabilities capabilitiesOf(LimelightModel model) {
    return new MonocularCameraCapabilities(true, model.hasInternalIMU(), model.hasRewind(), true);
  }

  @Override
  @Trace
  public void updateInputs(MonocularCameraTelemetry telemetry) {
    LimelightResults results = limelight.getLatestResults();
    updateStatus(results, telemetry.status);
    updatePipeline(results, telemetry.pipeline);
    updateTiming(results, telemetry.timing);
    updateIdentity(results, telemetry.identity);
    updateIntrinsics(results, telemetry.intrinsics);
    updateIMU(results, telemetry.imu);
    updateRewind(results.rewind, telemetry.rewind);
  }

  private void updateStatus(LimelightResults results, MonocularCameraStatusAutoLogged status) {
    status.connected = limelight.isConnected();
    status.frameDecodeStatus = LimelightConversions.toFrameDecodeStatus(results.status);
    status.frameIndex = results.frameIndex;
    // Limelight stamps a frame when it arrives; the capture happened one total latency earlier
    status.frameTimestamp =
        results.receiveTimestampSeconds == 0
            ? Seconds.of(0.0)
            : Seconds.of(
                results.receiveTimestampSeconds
                    - (results.captureLatencyMillis + results.targetingLatencyMillis) / 1e3);

    TimestampedRaw[] queued = limelight.readRawFrameQueue();
    status.frames = new byte[queued.length][];
    status.receiveTimestamps = new double[queued.length];
    status.pipelineIndices = new int[queued.length];
    for (int i = 0; i < queued.length; i++) {
      status.frames[i] = queued[i].value;
      status.receiveTimestamps[i] = queued[i].timestamp / LimelightFrameDecoder.NT_TICKS_PER_SECOND;
      // Limelight frames carry their own pipeline index
      status.pipelineIndices[i] = -1;
    }
  }

  private static void updatePipeline(
      LimelightResults results, MonocularCameraPipelineAutoLogged pipeline) {
    pipeline.pipelineIndex = results.pipelineIndex;
    pipeline.pipelineType = LimelightConversions.toPipelineType(results.pipelineType);
    pipeline.pipelineOverrideState =
        LimelightConversions.toPipelineOverrideState(results.pipelineConfigurationOverrideState);
    pipeline.sharedFieldMapState =
        LimelightConversions.toSharedFieldMapState(results.sharedMapState);
  }

  private static void updateTiming(
      LimelightResults results, MonocularCameraTimingAutoLogged timing) {
    // Limelight reports one frame rate, the camera's; it processes every frame it captures
    // unless throttled
    timing.captureFPS = results.hardware.fps;
    timing.captureLatency = Milliseconds.of(results.captureLatencyMillis);
    timing.processingLatency = Milliseconds.of(results.targetingLatencyMillis);
  }

  private void updateIdentity(
      LimelightResults results, MonocularCameraIdentityAutoLogged identity) {
    identity.cameraSensorID = results.hardware.cameraId;
    identity.coprocessorName = limelight.getName();
    identity.reportedCameraPose = results.cameraPoseRobotSpace;
  }

  private static void updateIntrinsics(
      LimelightResults results, MonocularCameraIntrinsicsAutoLogged intrinsics) {
    CameraIntrinsics reported = results.intrinsics;
    intrinsics.customCalibration = reported.customCalibration;
    intrinsics.lensModel = LimelightConversions.LENS_MODEL;
    // A malformed calibration must not take the robot loop down; log it as unreported instead
    try {
      intrinsics.cameraMatrix = LimelightConversions.toCameraMatrix(reported.cameraMatrix);
    } catch (IllegalArgumentException e) {
      intrinsics.cameraMatrix = CameraMatrix.UNREPORTED;
    }
    try {
      intrinsics.openCVDistortion =
          LimelightConversions.toOpenCVDistortion(reported.distortionCoefficients);
    } catch (IllegalArgumentException e) {
      intrinsics.openCVDistortion = OpenCVDistortion.NONE;
    }
    intrinsics.horizontalFOV = Degrees.of(reported.hfovDegrees);
    intrinsics.verticalFOV = Degrees.of(reported.vfovDegrees);
    intrinsics.resolutionWidthPixels = (int) reported.resolutionWidthPixels;
    intrinsics.resolutionHeightPixels = (int) reported.resolutionHeightPixels;
    intrinsics.focusMetric = results.focusMetric;
  }

  private static void updateIMU(LimelightResults results, MonocularCameraIMUAutoLogged imu) {
    IMUData reported = results.imu;
    imu.imuMode = LimelightConversions.toInternalIMUMode(results.robotOrientation.imuMode);
    imu.imuAssistAlpha = results.robotOrientation.alpha;
    imu.interpolatedRobotYaw = Degrees.of(results.robotOrientation.interpolatedYawDegrees);
    // Limelight's own simulator reports gravity as 9.81, so acceleration is in m/s²
    imu.accelerationX = MetersPerSecondPerSecond.of(reported.accelX);
    imu.accelerationY = MetersPerSecondPerSecond.of(reported.accelY);
    imu.accelerationZ = MetersPerSecondPerSecond.of(reported.accelZ);
    imu.angularVelocityX = DegreesPerSecond.of(reported.gyroXDegreesPerSecond);
    imu.angularVelocityY = DegreesPerSecond.of(reported.gyroYDegreesPerSecond);
    imu.angularVelocityZ = DegreesPerSecond.of(reported.gyroZDegreesPerSecond);
    imu.quaternion = reported.quaternion;
    imu.roll = Degrees.of(reported.rollDegrees);
    imu.pitch = Degrees.of(reported.pitchDegrees);
    imu.yaw = Degrees.of(reported.yawDegrees);
    imu.yawOffset = Degrees.of(reported.yawOffsetDegrees);
    imu.robotYaw = Degrees.of(reported.robotYawDegrees);
  }

  private static void updateRewind(RewindData reported, MonocularCameraRewindAutoLogged rewind) {
    rewind.enabled = reported.enabled;
    rewind.storedDuration = Seconds.of(reported.storedSeconds);
    rewind.frameCount = reported.frameCount;
    rewind.bufferUsage = reported.bufferUsage;
    rewind.flushing = reported.flushing;
    rewind.latencyPenalty = Microseconds.of(reported.latencyPenaltyMicros);
  }

  /**
   * Sets the camera's pose relative to the robot, overriding the one set in its web interface.
   *
   * @param pose the camera's pose in robot space
   */
  @Override
  public void setPose(Pose3d pose) {
    limelight.setCameraPoseRobotSpaceOverride(pose);
  }

  @Override
  public void setRobotOrientation(Angle yaw, AngularVelocity yawRate) {
    limelight.setRobotOrientation(yaw.in(Degrees), yawRate.in(DegreesPerSecond), 0, 0, 0, 0);
  }

  @Override
  @Trace
  public void setControl(MonocularCameraRequest request) {
    switch (request) {
      case MonocularCameraRequest.SetPipeline r -> setPipeline(r.pipeline());
      case MonocularCameraRequest.SetIMUMode r -> {
        if (r.mode() != InternalIMUMode.EXTERNAL && !model.hasInternalIMU()) {
          requireModel(false, "internal IMU", r);
        }
        limelight.setIMUMode(LimelightConversions.toLimelightIMUMode(r.mode()));
      }
      case MonocularCameraRequest.SetIMUAssistAlpha r -> {
        requireModel(model.hasInternalIMU(), "internal IMU", r);
        limelight.setIMUAssistAlpha(r.alpha());
      }
      case MonocularCameraRequest.SetThrottle r -> limelight.setThrottle(r.skippedFrames());
      case MonocularCameraRequest.SetFrameRateLimit r ->
          throw unsupported("frame rate limits; use SetThrottle", r);
      case MonocularCameraRequest.SetProcessingEnabled r ->
          throw unsupported("turning processing off; use SetThrottle", r);
      case MonocularCameraRequest.SetDriverMode r ->
          throw unsupported("driver mode; select a viewfinder pipeline", r);
      case MonocularCameraRequest.SetLEDMode r -> {
        requireModel(model.hasLEDs(), "illumination LEDs", r);
        limelight.setLEDMode(LimelightConversions.toLimelightLEDMode(r.mode()));
      }
      case MonocularCameraRequest.SetTagIdFilter r -> {
        if (r.tagIds().length == 0) {
          limelight.clearFiducialIdFiltersOverride();
        } else {
          limelight.setFiducialIdFiltersOverride(r.tagIds());
        }
      }
      case MonocularCameraRequest.SetPriorityTagId r -> {
        if (r.tagId() < 0) {
          limelight.clearPriorityTagIdOverride();
        } else {
          limelight.setPriorityTagIdOverride(r.tagId());
        }
      }
      case MonocularCameraRequest.SetCropWindow r ->
          limelight.setCropWindowOverride(r.minX(), r.maxX(), r.minY(), r.maxY());
      case MonocularCameraRequest.ClearCropWindow _ -> limelight.clearCropWindowOverride();
      case MonocularCameraRequest.SetKeystone r ->
          limelight.setKeystoneOverride(r.horizontal(), r.vertical());
      case MonocularCameraRequest.SetTagDownscale r -> {
        if (r.downscale() == TagDownscale.PIPELINE_CONTROL) {
          limelight.clearFiducialDownscalingOverride();
        } else {
          limelight.setFiducialDownscalingOverride(
              LimelightConversions.toLimelightDownscale(r.downscale()));
        }
      }
      case MonocularCameraRequest.SetTagOffset r ->
          limelight.setFiducial3DOffsetOverride(r.offset());
      case MonocularCameraRequest.SetScriptInputs r -> limelight.setPythonScriptData(r.inputs());
      case MonocularCameraRequest.ResetCounter _ -> limelight.resetCounter();
      case MonocularCameraRequest.TriggerSnapshot _ -> limelight.triggerSnapshot();
      case MonocularCameraRequest.TriggerProcessedSnapshot r ->
          throw unsupported("processed snapshots", r);
      case MonocularCameraRequest.SetRewindEnabled r -> {
        requireModel(model.hasRewind(), "rewind buffer", r);
        limelight.setRewindEnabled(r.enabled());
      }
      case MonocularCameraRequest.TriggerRewindCapture r -> {
        requireModel(model.hasRewind(), "rewind buffer", r);
        limelight.triggerRewindCapture(r.duration().in(Seconds));
      }
    }
  }

  /**
   * Switches to a pipeline. A stored pipeline clears any deployed one first; a deployed pipeline
   * selects its slot, then replaces that slot's contents with the deployed file.
   */
  private void setPipeline(CameraPipeline pipeline) {
    switch (pipeline) {
      case CameraPipeline.Stored stored -> {
        limelight.clearPipelineConfigurationOverride();
        limelight.setPipelineIndex(stored.index());
      }
      case CameraPipeline.Deployed deployed -> {
        limelight.setPipelineIndex(deployed.index());
        limelight.setPipelineConfigurationOverride(
            configurations.computeIfAbsent(
                deployed.name(), name -> PipelineConfiguration.fromString(deployed.contents())));
      }
    }
  }

  private static UnsupportedOperationException unsupported(
      String what, MonocularCameraRequest request) {
    return new UnsupportedOperationException("Limelight doesn't support " + what + ": " + request);
  }

  private void requireModel(boolean has, String what, MonocularCameraRequest request) {
    if (!has) {
      throw new UnsupportedOperationException(model + " has no " + what + ": " + request);
    }
  }
}
