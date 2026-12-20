package edu.wpi.team190.gompeilib.io.camera.monocular.outputs;

import edu.wpi.team190.gompeilib.io.camera.monocular.config.CameraPipeline;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.InternalIMUMode;
import java.util.Objects;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.units.measure.Time;

/**
 * A vendor-neutral camera request. There is exactly one record per camera control, so a vendor
 * implementation is an exhaustive {@code switch} over this hierarchy, and throws {@link
 * UnsupportedOperationException} for any its device can't run.
 */
public sealed interface MonocularCameraRequest {
  /**
   * Switches to one of the camera's pipelines. Send it through {@link
   * edu.wpi.team190.gompeilib.io.camera.monocular.MonocularCamera#setPipeline}, which tracks the
   * switch, rather than straight to the IO.
   *
   * @param pipeline the pipeline
   */
  record SetPipeline(CameraPipeline pipeline) implements MonocularCameraRequest {
    public SetPipeline {
      Objects.requireNonNull(pipeline, "pipeline");
    }
  }

  /**
   * Sets how the camera fuses its internal IMU with the robot's orientation.
   *
   * @param mode the mode
   */
  record SetIMUMode(InternalIMUMode mode) implements MonocularCameraRequest {
    public SetIMUMode {
      Objects.requireNonNull(mode, "mode");
    }
  }

  /**
   * Sets the filter weight of the IMU assist modes.
   *
   * @param alpha the weight, from 0 to 1
   */
  record SetIMUAssistAlpha(double alpha) implements MonocularCameraRequest {}

  /**
   * Skips frames between processed ones, to cut heat and load, such as while disabled.
   *
   * @param skippedFrames frames skipped per processed frame; 0 processes every frame
   */
  record SetThrottle(int skippedFrames) implements MonocularCameraRequest {}

  /**
   * Caps the frame rate.
   *
   * @param framesPerSecond the cap, or 0 for none
   */
  record SetFrameRateLimit(int framesPerSecond) implements MonocularCameraRequest {}

  /**
   * Turns frame processing on or off.
   *
   * @param enabled whether the camera processes frames
   */
  record SetProcessingEnabled(boolean enabled) implements MonocularCameraRequest {}

  /**
   * Streams video without processing, for a driver to watch.
   *
   * @param enabled whether driver mode is on
   */
  record SetDriverMode(boolean enabled) implements MonocularCameraRequest {}

  /**
   * Sets the camera's LEDs.
   *
   * @param mode the LED mode
   */
  record SetLEDMode(CameraLEDMode mode) implements MonocularCameraRequest {
    public SetLEDMode {
      Objects.requireNonNull(mode, "mode");
    }
  }

  /**
   * Limits which tags the camera localizes with, overriding the pipeline's filter.
   *
   * @param tagIds the tags to use; empty returns to the pipeline's filter
   */
  record SetTagIdFilter(int[] tagIds) implements MonocularCameraRequest {
    public SetTagIdFilter {
      tagIds = tagIds.clone();
    }

    @Override
    public int[] tagIds() {
      return tagIds.clone();
    }
  }

  /**
   * Sets the tag the camera targets first, overriding the pipeline's.
   *
   * @param tagId the tag, or -1 to return to the pipeline's
   */
  record SetPriorityTagId(int tagId) implements MonocularCameraRequest {}

  /**
   * Limits processing to a window of the image, overriding the pipeline's crop. Coordinates run
   * from -1 to 1 across the image.
   *
   * @param minX the window's left edge
   * @param maxX the window's right edge
   * @param minY the window's bottom edge
   * @param maxY the window's top edge
   */
  record SetCropWindow(double minX, double maxX, double minY, double maxY)
      implements MonocularCameraRequest {}

  /** Returns to the pipeline's crop. */
  record ClearCropWindow() implements MonocularCameraRequest {}

  /**
   * Skews the image to correct a camera mounted at an angle.
   *
   * @param horizontal horizontal keystone, from -1 to 1
   * @param vertical vertical keystone, from -1 to 1
   */
  record SetKeystone(double horizontal, double vertical) implements MonocularCameraRequest {}

  /**
   * Sets how much tag detection downscales the image, trading range for speed.
   *
   * @param downscale the downscale, or {@link TagDownscale#PIPELINE_CONTROL} for the pipeline's
   */
  record SetTagDownscale(TagDownscale downscale) implements MonocularCameraRequest {
    public SetTagDownscale {
      Objects.requireNonNull(downscale, "downscale");
    }
  }

  /**
   * Moves the point the camera targets on each tag.
   *
   * @param offset the offset from the tag's center, in the tag's frame
   */
  record SetTagOffset(Translation3d offset) implements MonocularCameraRequest {
    public SetTagOffset {
      Objects.requireNonNull(offset, "offset");
    }
  }

  /**
   * Sends numbers to a script pipeline.
   *
   * @param inputs the numbers
   */
  record SetScriptInputs(double[] inputs) implements MonocularCameraRequest {
    public SetScriptInputs {
      inputs = inputs.clone();
    }

    @Override
    public double[] inputs() {
      return inputs.clone();
    }
  }

  /** Resets a counter pipeline's count. */
  record ResetCounter() implements MonocularCameraRequest {}

  /** Saves the camera's current input image. */
  record TriggerSnapshot() implements MonocularCameraRequest {}

  /** Saves the camera's current processed image. */
  record TriggerProcessedSnapshot() implements MonocularCameraRequest {}

  /**
   * Turns the on-camera rewind buffer on or off.
   *
   * @param enabled whether the buffer records
   */
  record SetRewindEnabled(boolean enabled) implements MonocularCameraRequest {}

  /**
   * Saves the end of the rewind buffer to disk.
   *
   * @param duration how much to save, back from now
   */
  record TriggerRewindCapture(Time duration) implements MonocularCameraRequest {
    public TriggerRewindCapture {
      Objects.requireNonNull(duration, "duration");
    }
  }
}
