package edu.wpi.team190.gompeilib.robot.subsystems.vision;

import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.RadiansPerSecond;

import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.FiducialObservation;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.FrameObservation;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.MonocularCameraObservations;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.PoseObservation;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.PoseSolver;
import edu.wpi.team190.gompeilib.robot.subsystems.vision.data.VisionPoseObservation;
import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.linalg.VecBuilder;

/**
 * Turns one camera's pose observations into weighted pose measurements, frame by frame.
 *
 * <p>Each frame can carry a pose solved from the tags alone (single- or multi-tag) and one solved
 * with the robot's heading fixed. Either is dropped if it is no newer than the last accepted one,
 * has no tags, its tags are too far, or it lands off the field; a single-tag pose also if it is
 * ambiguous, and a heading-constrained one also while the robot turns fast. When the
 * heading-constrained pose is accepted it sets X and Y, and the other pose may add heading. When
 * only the other pose is accepted it sets X and Y, and heading too if it passes the theta gate. The
 * theta gate needs more than one tag, a nearly still robot, and low average tag ambiguity.
 */
final class VisionPoseFilter {
  private final VisionConfig config;
  private final VisionStdDevs stdDevs;
  private double lastTagsOnlyTimestamp = -1.0;
  private double lastHeadingConstrainedTimestamp = -1.0;

  VisionPoseFilter(VisionConfig config, VisionStdDevs stdDevs) {
    this.config = config;
    this.stdDevs = stdDevs;
  }

  /**
   * Weighs the poses of every frame, oldest first.
   *
   * @param observations what the camera saw since the last cycle
   * @param velocities the robot's velocities, robot-relative
   * @param field the field, for bounds; null skips the bounds check
   * @return the accepted measurements
   */
  List<VisionPoseObservation> filter(
      MonocularCameraObservations observations, ChassisVelocities velocities, Field field) {
    List<VisionPoseObservation> accepted = new ArrayList<>();
    for (FrameObservation frame : observations.frames()) {
      PoseObservation tagsOnly = null;
      PoseObservation headingConstrained = null;
      for (PoseObservation pose : observations.poses()) {
        if (pose.frameIndex() != frame.frameIndex()) {
          continue;
        }
        if (pose.solver() == PoseSolver.MULTI_TAG_HEADING_CONSTRAINED) {
          headingConstrained = pose;
        } else {
          tagsOnly = pose;
        }
      }
      List<FiducialObservation> fiducials = new ArrayList<>();
      for (FiducialObservation fiducial : observations.fiducials()) {
        if (fiducial.frameIndex() == frame.frameIndex()) {
          fiducials.add(fiducial);
        }
      }
      filterFrame(tagsOnly, headingConstrained, fiducials, velocities, field, accepted);
    }
    return accepted;
  }

  private void filterFrame(
      PoseObservation tagsOnly,
      PoseObservation headingConstrained,
      List<FiducialObservation> fiducials,
      ChassisVelocities velocities,
      Field field,
      List<VisionPoseObservation> accepted) {
    boolean tagsOnlyValid =
        tagsOnly != null
            && isFresh(tagsOnly.timestampSeconds(), lastTagsOnlyTimestamp)
            && isUsable(tagsOnly, field)
            && (tagsOnly.solver() != PoseSolver.SINGLE_TAG || isUnambiguous(tagsOnly.ambiguity()));
    boolean headingConstrainedValid =
        headingConstrained != null
            && isFresh(headingConstrained.timestampSeconds(), lastHeadingConstrainedTimestamp)
            && isUsable(headingConstrained, field)
            && Math.abs(velocities.omega)
                <= config.maxHeadingConstrainedYawRate.in(RadiansPerSecond);

    Set<Integer> tagIds = new HashSet<>();
    for (FiducialObservation fiducial : fiducials) {
      tagIds.add(fiducial.tagId());
    }

    if (headingConstrainedValid) {
      lastHeadingConstrainedTimestamp = headingConstrained.timestampSeconds();
      double xy = scale(stdDevs.headingConstrainedXY(), headingConstrained);
      accepted.add(measurement(headingConstrained, tagIds, xy, xy, Double.POSITIVE_INFINITY));
      // The tags-only pose adds heading only when it passes the theta gate
      if (tagsOnlyValid) {
        lastTagsOnlyTimestamp = tagsOnly.timestampSeconds();
        if (passesThetaGate(tagsOnly, fiducials, velocities)) {
          accepted.add(
              measurement(
                  tagsOnly,
                  tagIds,
                  Double.POSITIVE_INFINITY,
                  Double.POSITIVE_INFINITY,
                  scale(stdDevs.multiTagTheta(), tagsOnly)));
        }
      }
    } else if (tagsOnlyValid) {
      lastTagsOnlyTimestamp = tagsOnly.timestampSeconds();
      double xy = scale(stdDevs.multiTagXY(), tagsOnly);
      double theta =
          passesThetaGate(tagsOnly, fiducials, velocities)
              ? scale(stdDevs.multiTagTheta(), tagsOnly)
              : Double.POSITIVE_INFINITY;
      accepted.add(measurement(tagsOnly, tagIds, xy, xy, theta));
    }
  }

  private static boolean isFresh(double timestamp, double lastTimestamp) {
    return timestamp > 0.0 && timestamp > lastTimestamp;
  }

  private boolean isUsable(PoseObservation pose, Field field) {
    double distance = pose.averageTagDistanceMeters();
    return pose.tagCount() > 0
        && distance > 0
        && distance <= config.maxTagDistance.in(Meters)
        && isWithinField(pose.robotPose().toPose2d(), field);
  }

  private boolean isWithinField(Pose2d pose, Field field) {
    if (field == null) {
      return true;
    }
    double margin = config.fieldBorderMargin.in(Meters);
    return pose.getX() >= -margin
        && pose.getX() <= field.getFieldLength() + margin
        && pose.getY() >= -margin
        && pose.getY() <= field.getFieldWidth() + margin;
  }

  private boolean isUnambiguous(double ambiguity) {
    return ambiguity >= 0 && ambiguity < config.ambiguityThreshold;
  }

  private boolean passesThetaGate(
      PoseObservation pose, List<FiducialObservation> fiducials, ChassisVelocities velocities) {
    double averageAmbiguity =
        fiducials.stream()
            .mapToDouble(FiducialObservation::ambiguity)
            .average()
            .orElse(Double.MAX_VALUE);
    double maxVelocity = config.thetaGateMaxVelocity.in(MetersPerSecond);
    return pose.tagCount() > 1
        && Math.abs(velocities.vx) <= maxVelocity
        && Math.abs(velocities.vy) <= maxVelocity
        && Math.abs(velocities.omega) <= config.thetaGateMaxAngularVelocity.in(RadiansPerSecond)
        && averageAmbiguity < config.ambiguityThreshold;
  }

  private double scale(double coefficient, PoseObservation pose) {
    return coefficient
        * Math.pow(pose.averageTagDistanceMeters(), config.stdDevDistanceExponent)
        / Math.pow(pose.tagCount(), config.stdDevTagCountExponent);
  }

  private static VisionPoseObservation measurement(
      PoseObservation pose, Set<Integer> tagIds, double x, double y, double theta) {
    return new VisionPoseObservation(
        pose.robotPose().toPose2d(),
        Set.copyOf(tagIds),
        pose.timestampSeconds(),
        VecBuilder.fill(x, y, theta));
  }
}
