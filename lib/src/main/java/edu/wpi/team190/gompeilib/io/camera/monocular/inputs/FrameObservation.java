package edu.wpi.team190.gompeilib.io.camera.monocular.inputs;

import org.wpilib.math.geometry.Pose3d;

/**
 * One processed frame. The other observations name their frame by {@link #frameIndex}.
 *
 * @param frameIndex the frame's counter
 * @param timestampSeconds capture time, on the robot's clock
 * @param latencySeconds capture to publish
 * @param pipelineIndex the pipeline that produced the frame
 * @param pipelineType what that pipeline looks for
 * @param pipelineOverrideActive whether a robot-deployed pipeline produced the frame
 * @param robotToCamera where the camera sat on the robot when it captured the frame
 */
public record FrameObservation(
    long frameIndex,
    double timestampSeconds,
    double latencySeconds,
    int pipelineIndex,
    PipelineType pipelineType,
    boolean pipelineOverrideActive,
    Pose3d robotToCamera) {
  /**
   * Gets this frame with the camera at another pose.
   *
   * @param robotToCamera where the camera sat when it captured the frame
   * @return the frame
   */
  public FrameObservation withRobotToCamera(Pose3d robotToCamera) {
    return new FrameObservation(
        frameIndex,
        timestampSeconds,
        latencySeconds,
        pipelineIndex,
        pipelineType,
        pipelineOverrideActive,
        robotToCamera);
  }
}
