package edu.wpi.team190.gompeilib.io.camera.monocular.config;

import static org.wpilib.units.Units.Seconds;

import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.InternalIMUMode;
import java.util.List;
import lombok.Builder;
import lombok.NonNull;
import org.wpilib.units.measure.Time;

/** Everything one monocular camera needs. */
@Builder(setterPrefix = "with", toBuilder = true)
public class MonocularCameraConfig {
  /**
   * The camera's name: a Limelight's NetworkTables name, such as {@code limelight-front}, or {@code
   * Limelight.SYSTEMCORE_USB0} and on for a USB camera on SystemCore.
   */
  @NonNull public final String name;

  /** Where the camera sits on the robot. */
  @NonNull public final CameraMount mount;

  /**
   * The pipelines the camera can run, with distinct names and indices; the first is selected at
   * startup.
   */
  @NonNull public final List<CameraPipeline> pipelines;

  /**
   * Whether the camera records a rewind buffer and saves clips of each enabled period, on cameras
   * that have one.
   */
  @Builder.Default public final boolean rewindEnabled = false;

  /**
   * How long each saved rewind clip is. While enabled, a clip is saved this often, and one more on
   * disable covers the time since the last. Limelight caps clips at 165 s.
   */
  @NonNull @Builder.Default public final Time rewindClipLength = Seconds.of(165);

  /**
   * How many frames the camera skips between processed frames while disabled, to run cooler, on
   * cameras that can throttle. Tuning mode processes every frame. Enabled always processes every
   * frame.
   */
  @Builder.Default public final int disabledThrottle = 190;

  /** The IMU mode while disabled, on cameras with an internal IMU. */
  @NonNull @Builder.Default
  public final InternalIMUMode disabledIMUMode = InternalIMUMode.EXTERNAL_SEED_INTERNAL;

  /** The IMU mode while enabled, on cameras with an internal IMU. */
  @NonNull @Builder.Default
  public final InternalIMUMode enabledIMUMode = InternalIMUMode.INTERNAL_EXTERNAL_ASSIST;

  /**
   * How strongly the internal IMU is pulled toward the robot's heading in assisted modes, on
   * cameras with an internal IMU.
   */
  @Builder.Default public final double imuAssistAlpha = 0.001;
}
