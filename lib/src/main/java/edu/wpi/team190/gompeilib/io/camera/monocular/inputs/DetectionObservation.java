package edu.wpi.team190.gompeilib.io.camera.monocular.inputs;

/**
 * One object detected in one frame. Angles are positive right and up, from the lens's optical axis.
 * The class name is logged beside it, since a logged record can't hold a string.
 *
 * @param frameIndex the frame it was seen in
 * @param timestampSeconds the frame's capture time, on the robot's clock
 * @param classId the detector's class ID
 * @param confidence detector confidence, from 0 to 1
 * @param txDegrees horizontal angle to the object's center
 * @param tyDegrees vertical angle to the object's center
 * @param areaPercent fraction of the image it covers, from 0 to 100
 * @param trackId the tracker's ID for the object across frames, or -1 if untracked
 * @param corners its bounding box corners in pixels
 */
public record DetectionObservation(
    long frameIndex,
    double timestampSeconds,
    int classId,
    double confidence,
    double txDegrees,
    double tyDegrees,
    double areaPercent,
    int trackId,
    TargetCorners corners) {}
