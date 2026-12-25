package edu.wpi.team190.gompeilib.io.camera.monocular.inputs;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.DegreesPerSecond;
import static org.wpilib.units.Units.MetersPerSecondPerSecond;
import static org.wpilib.units.Units.Milliseconds;
import static org.wpilib.units.Units.Seconds;

import edu.wpi.team190.gompeilib.io.camera.coprocessor.inputs.CoprocessorTelemetry;
import org.littletonrobotics.junction.AutoLog;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Quaternion;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.LinearAcceleration;
import org.wpilib.units.measure.Time;

/**
 * Everything one monocular camera sensor reports, split into groups that each log under their own
 * name. Each group is its own {@link AutoLog} class. Every group is read and logged every cycle.
 * The computer that processes the camera's frames reports separately, in {@link
 * CoprocessorTelemetry}, since one processor may serve several cameras. Fields a device doesn't
 * report stay at their defaults.
 */
public class MonocularCameraTelemetry {
  /** Connection and the latest frame. */
  @AutoLog
  public static class MonocularCameraStatus {
    /** Whether the camera is connected and producing frames. */
    public boolean connected = false;

    /** The status of the latest decoded frame. */
    public FrameDecodeStatus frameDecodeStatus = FrameDecodeStatus.NO_DATA;

    /**
     * Frame counter, or -1 before the first frame. A counter that stops means the camera stalled.
     */
    public long frameIndex = -1;

    /** Capture timestamp of the latest frame, on the robot's clock. */
    public Time frameTimestamp = Seconds.of(0.0);
  }

  /** Everything observed in the frames received since the last cycle, oldest first. */
  @AutoLog
  public static class MonocularCameraFrames {
    /** Every frame. */
    public FrameObservation[] frames = new FrameObservation[] {};

    /** Fiducials, across every frame. */
    public FiducialObservation[] fiducials = new FiducialObservation[] {};

    /** Robot poses, solved against the camera pose the device was told. */
    public PoseObservation[] poses = new PoseObservation[] {};

    /** Detected objects, across every frame. */
    public DetectionObservation[] detections = new DetectionObservation[] {};

    /** Class name of each detection, by index into {@link #detections}. */
    public String[] detectionClassNames = new String[] {};

    /**
     * Replaces everything held with new observations.
     *
     * @param observations the observations
     */
    public void set(MonocularCameraObservations observations) {
      frames = observations.frames();
      fiducials = observations.fiducials();
      poses = observations.poses();
      detections = observations.detections();
      detectionClassNames = observations.detectionClassNames();
    }

    /**
     * Gets everything held.
     *
     * @return the observations
     */
    public MonocularCameraObservations get() {
      return new MonocularCameraObservations(
          frames, fiducials, poses, detections, detectionClassNames);
    }
  }

  /** What the camera is running. */
  @AutoLog
  public static class MonocularCameraPipeline {
    /** Active pipeline index. */
    public int pipelineIndex = 0;

    /** What the active pipeline looks for, as the device reports it. */
    public PipelineType pipelineType = PipelineType.UNKNOWN;

    /** The state of the pipeline the robot deployed, if any. */
    public PipelineOverrideState pipelineOverrideState = PipelineOverrideState.NOT_SUPPORTED;

    /** The state of the field map the robot deployed, if any. */
    public SharedFieldMapState sharedFieldMapState = SharedFieldMapState.NOT_SUPPORTED;

    /** Whether the camera streams video without processing. */
    public boolean driverMode = false;

    /** Whether the camera is processing frames. */
    public boolean processingEnabled = true;

    /** Frame rate cap the robot set, in FPS, or 0 if none. */
    public int frameRateLimit = 0;
  }

  /** Frame rates, latency, and time sync. */
  @AutoLog
  public static class MonocularCameraTiming {
    /** Rate frames are captured at, in FPS. */
    public double captureFPS = 0.0;

    /** Rate frames are processed at, in FPS. */
    public double processingFPS = 0.0;

    /** Time from exposure until the frame reaches the pipeline. */
    public Time captureLatency = Milliseconds.of(0.0);

    /** Time the pipeline spent processing the frame. */
    public Time processingLatency = Milliseconds.of(0.0);

    /** Time since the camera last heard from the robot's time sync server. */
    public Time timeSinceLastTimeSync = Milliseconds.of(0.0);
  }

  /** Values that rarely or never change. */
  @AutoLog
  public static class MonocularCameraIdentity {
    /** Camera sensor ID. */
    public String cameraSensorID = "";

    /** Name of the coprocessor this camera's frames are processed on. */
    public String coprocessorName = "";

    /** The camera's pose in robot space, as the camera itself has it configured. */
    public Pose3d reportedCameraPose = Pose3d.ZERO;
  }

  /** The lens and sensor. */
  @AutoLog
  public static class MonocularCameraIntrinsics {
    /** Whether a custom calibration is being used. */
    public boolean customCalibration = false;

    /** The pinhole camera matrix. */
    public CameraMatrix cameraMatrix = CameraMatrix.UNREPORTED;

    /** Which distortion field below is in use. */
    public LensModel lensModel = LensModel.OPENCV;

    /** The distortion when {@link #lensModel} is {@link LensModel#OPENCV}. */
    public OpenCVDistortion openCVDistortion = OpenCVDistortion.NONE;

    /** The distortion when {@link #lensModel} is {@link LensModel#FISHEYE}. */
    public FisheyeDistortion fisheyeDistortion = FisheyeDistortion.NONE;

    /** The horizontal FOV of the camera lens. */
    public Angle horizontalFOV = Degrees.of(0.0);

    /** The vertical FOV of the camera lens. */
    public Angle verticalFOV = Degrees.of(0.0);

    /** Processing resolution pixel width. */
    public int resolutionWidthPixels = 0;

    /** Processing resolution pixel height. */
    public int resolutionHeightPixels = 0;

    /** Sensor exposure time. */
    public Time exposure = Milliseconds.of(0.0);

    /** Sensor gain, in the device's own scale. */
    public double gain = 0.0;

    /** Focus metric for focus assist; higher is sharper. */
    public double focusMetric = 0.0;
  }

  /** The camera's internal IMU, for cameras with one. */
  @AutoLog
  public static class MonocularCameraIMU {
    /** How the camera fuses its internal IMU with the robot's orientation. */
    public InternalIMUMode imuMode = InternalIMUMode.UNKNOWN;

    /** Filter weight of the IMU assist modes, from 0 to 1. */
    public double imuAssistAlpha = 0.0;

    /** The robot yaw the camera interpolated to the frame's capture time. */
    public Angle interpolatedRobotYaw = Degrees.of(0.0);

    /** Acceleration along the camera's X (forward) axis. */
    public LinearAcceleration accelerationX = MetersPerSecondPerSecond.of(0.0);

    /** Acceleration along the camera's Y (left) axis. */
    public LinearAcceleration accelerationY = MetersPerSecondPerSecond.of(0.0);

    /** Acceleration along the camera's Z (up) axis. */
    public LinearAcceleration accelerationZ = MetersPerSecondPerSecond.of(0.0);

    /** Angular velocity about the camera's X axis. */
    public AngularVelocity angularVelocityX = DegreesPerSecond.of(0.0);

    /** Angular velocity about the camera's Y axis. */
    public AngularVelocity angularVelocityY = DegreesPerSecond.of(0.0);

    /** Angular velocity about the camera's Z axis. */
    public AngularVelocity angularVelocityZ = DegreesPerSecond.of(0.0);

    /** Orientation quaternion. */
    public Quaternion quaternion = new Quaternion();

    /** Roll (rotation about X). */
    public Angle roll = Degrees.of(0.0);

    /** Pitch (rotation about Y). */
    public Angle pitch = Degrees.of(0.0);

    /** Raw yaw (rotation about Z), before {@link #yawOffset}. */
    public Angle yaw = Degrees.of(0.0);

    /** Offset applied to {@link #yaw}. */
    public Angle yawOffset = Degrees.of(0.0);

    /** Fused robot yaw, including {@link #yawOffset}: the yaw the camera localizes with. */
    public Angle robotYaw = Degrees.of(0.0);
  }

  /** The on-camera rewind buffer, for cameras with one. */
  @AutoLog
  public static class MonocularCameraRewind {
    /** Whether rewind recording is enabled. */
    public boolean enabled = false;

    /** Duration stored in the buffer. */
    public Time storedDuration = Seconds.of(0.0);

    /** Number of frames stored in the buffer. */
    public long frameCount = 0;

    /** Fraction of buffer capacity used, from 0 to 1. */
    public double bufferUsage = 0.0;

    /** Whether a rewind capture is being written to disk. */
    public boolean flushing = false;

    /** Main-thread latency the buffer adds. */
    public Time latencyPenalty = Milliseconds.of(0.0);
  }

  /** Connection and the latest frame. */
  public final MonocularCameraStatusAutoLogged status = new MonocularCameraStatusAutoLogged();

  /** Everything observed since the last cycle. */
  public final MonocularCameraFramesAutoLogged frames = new MonocularCameraFramesAutoLogged();

  /** What the camera is running. */
  public final MonocularCameraPipelineAutoLogged pipeline = new MonocularCameraPipelineAutoLogged();

  /** Frame rates, latency, and time sync. */
  public final MonocularCameraTimingAutoLogged timing = new MonocularCameraTimingAutoLogged();

  /** Values that rarely or never change. */
  public final MonocularCameraIdentityAutoLogged identity = new MonocularCameraIdentityAutoLogged();

  /** The lens and sensor. */
  public final MonocularCameraIntrinsicsAutoLogged intrinsics =
      new MonocularCameraIntrinsicsAutoLogged();

  /** The internal IMU. */
  public final MonocularCameraIMUAutoLogged imu = new MonocularCameraIMUAutoLogged();

  /** The rewind buffer. */
  public final MonocularCameraRewindAutoLogged rewind = new MonocularCameraRewindAutoLogged();
}
