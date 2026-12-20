package edu.wpi.team190.gompeilib.io.camera.monocular.inputs;

import org.wpilib.math.geometry.Transform3d;

/**
 * One fiducial seen in one frame. Angles are positive right and up, from the lens's optical axis.
 * Transforms use WPILib's camera frame: X forward out of the lens, Y left, Z up.
 *
 * @param frameIndex the frame it was seen in
 * @param timestampSeconds the frame's capture time, on the robot's clock
 * @param tagId the fiducial's ID
 * @param txDegrees horizontal angle to the fiducial's center
 * @param tyDegrees vertical angle to the fiducial's center
 * @param areaPercent fraction of the image it covers, from 0 to 100
 * @param ambiguity how alike the two candidate poses are, from 0 to 1; lower is better
 * @param cameraToTag the more likely camera-to-fiducial transform
 * @param cameraToTagAlternate the other candidate, or identity if not reported
 * @param distanceMeters distance from the camera
 * @param corners its corners in pixels
 * @param cornerNoisePixels corner jitter, or -1 if not reported
 * @param tiltSigmaDegrees tilt uncertainty, or -1 if not reported
 */
public record FiducialObservation(
    long frameIndex,
    double timestampSeconds,
    int tagId,
    double txDegrees,
    double tyDegrees,
    double areaPercent,
    double ambiguity,
    Transform3d cameraToTag,
    Transform3d cameraToTagAlternate,
    double distanceMeters,
    TargetCorners corners,
    double cornerNoisePixels,
    double tiltSigmaDegrees) {}
