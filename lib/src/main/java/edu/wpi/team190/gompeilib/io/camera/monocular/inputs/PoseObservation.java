package edu.wpi.team190.gompeilib.io.camera.monocular.inputs;

import org.wpilib.math.geometry.Pose3d;

/**
 * A robot pose a camera solved from one frame, in WPILib's blue-origin field frame. The tags behind
 * it are the {@link FiducialObservation}s with the same frame index.
 *
 * @param frameIndex the frame it was solved from
 * @param timestampSeconds the frame's capture time, on the robot's clock
 * @param solver how it was solved
 * @param robotPose the robot's pose
 * @param tagCount how many tags it used
 * @param averageTagDistanceMeters average distance to those tags
 * @param averageTagAreaPercent average image area of those tags, from 0 to 100
 * @param tagSpanMeters largest distance between those tags
 * @param ambiguity single-tag ambiguity from 0 to 1, or 0 for multi-tag
 * @param reprojectionErrorPixels the solve's reprojection error, or 0 if not reported
 * @param reportedStdDevX the device's own standard deviation in X, meters, or 0 if not reported
 * @param reportedStdDevY the device's own standard deviation in Y, meters, or 0 if not reported
 * @param reportedStdDevYawDegrees the device's own yaw standard deviation, or 0 if not reported
 */
public record PoseObservation(
    long frameIndex,
    double timestampSeconds,
    PoseSolver solver,
    Pose3d robotPose,
    int tagCount,
    double averageTagDistanceMeters,
    double averageTagAreaPercent,
    double tagSpanMeters,
    double ambiguity,
    double reprojectionErrorPixels,
    double reportedStdDevX,
    double reportedStdDevY,
    double reportedStdDevYawDegrees) {
  /**
   * Gets this observation with another robot pose.
   *
   * @param robotPose the robot's field pose
   * @return the observation
   */
  public PoseObservation withRobotPose(Pose3d robotPose) {
    return new PoseObservation(
        frameIndex,
        timestampSeconds,
        solver,
        robotPose,
        tagCount,
        averageTagDistanceMeters,
        averageTagAreaPercent,
        tagSpanMeters,
        ambiguity,
        reprojectionErrorPixels,
        reportedStdDevX,
        reportedStdDevY,
        reportedStdDevYawDegrees);
  }
}
