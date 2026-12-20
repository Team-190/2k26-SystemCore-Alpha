package edu.wpi.team190.gompeilib.robot.subsystems.vision;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.DetectionObservation;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.FiducialObservation;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.FrameObservation;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.MonocularCameraObservations;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.PipelineType;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.PoseObservation;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.PoseSolver;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.TargetCorners;
import edu.wpi.team190.gompeilib.robot.subsystems.vision.data.VisionPoseObservation;
import java.util.ArrayList;
import java.util.List;
import java.util.Set;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.kinematics.ChassisVelocities;

public class VisionPoseFilterTest {
  private static final VisionStdDevs STD_DEVS = new VisionStdDevs(0.05, 10.0, 0.02);
  private static final ChassisVelocities STILL = new ChassisVelocities(0, 0, 0);
  private static final Pose3d ON_FIELD = new Pose3d(5, 4, 0, Rotation3d.ZERO);
  private static final double TOLERANCE = 1e-9;

  private Field field;
  private VisionPoseFilter filter;

  @BeforeEach
  public void setUp() {
    field = new Field();
    field.length = 16.5;
    field.width = 8.0;
    filter = new VisionPoseFilter(VisionConfig.DEFAULT, STD_DEVS);
  }

  /** One frame's worth of poses and tags */
  private static final class Frame {
    final List<FrameObservation> frames = new ArrayList<>();
    final List<FiducialObservation> fiducials = new ArrayList<>();
    final List<PoseObservation> poses = new ArrayList<>();
    final long index;
    final double timestamp;

    Frame(long index, double timestamp) {
      this.index = index;
      this.timestamp = timestamp;
      frames.add(
          new FrameObservation(
              index, timestamp, 0.02, 0, PipelineType.FIDUCIAL, false, Pose3d.ZERO));
    }

    Frame tags(double ambiguity, int... ids) {
      for (int id : ids) {
        fiducials.add(
            new FiducialObservation(
                index,
                timestamp,
                id,
                0,
                0,
                1,
                ambiguity,
                Transform3d.ZERO,
                Transform3d.ZERO,
                2,
                TargetCorners.NONE,
                0,
                0));
      }
      return this;
    }

    Frame pose(
        PoseSolver solver, Pose3d robotPose, int tagCount, double distance, double ambiguity) {
      poses.add(
          new PoseObservation(
              index, timestamp, solver, robotPose, tagCount, distance, 1, 0, ambiguity, 0, 0, 0,
              0));
      return this;
    }

    MonocularCameraObservations observations() {
      return new MonocularCameraObservations(
          frames.toArray(FrameObservation[]::new),
          fiducials.toArray(FiducialObservation[]::new),
          poses.toArray(PoseObservation[]::new),
          new DetectionObservation[0],
          new String[0]);
    }
  }

  private static double scaled(double coefficient, double distance, int tagCount) {
    return coefficient * Math.pow(distance, 1.2) / Math.pow(tagCount, 2.0);
  }

  @Test
  public void testHeadingConstrainedPoseSetsXYAndStillMultiTagAddsHeading() {
    MonocularCameraObservations observations =
        new Frame(1, 2.0)
            .tags(0.1, 3, 4)
            .pose(PoseSolver.MULTI_TAG, ON_FIELD, 2, 3.0, 0)
            .pose(PoseSolver.MULTI_TAG_HEADING_CONSTRAINED, ON_FIELD, 2, 3.0, 0)
            .observations();

    List<VisionPoseObservation> accepted = filter.filter(observations, STILL, field);
    assertEquals(2, accepted.size());

    VisionPoseObservation xy = accepted.get(0);
    assertEquals(Set.of(3, 4), xy.tagIds());
    assertEquals(2.0, xy.timestamp());
    assertEquals(scaled(0.02, 3.0, 2), xy.stddevs().get(0, 0), TOLERANCE);
    assertEquals(scaled(0.02, 3.0, 2), xy.stddevs().get(1, 0), TOLERANCE);
    assertEquals(Double.POSITIVE_INFINITY, xy.stddevs().get(2, 0));

    VisionPoseObservation heading = accepted.get(1);
    assertEquals(Double.POSITIVE_INFINITY, heading.stddevs().get(0, 0));
    assertEquals(scaled(10.0, 3.0, 2), heading.stddevs().get(2, 0), TOLERANCE);
  }

  @Test
  public void testMovingRobotGetsNoVisionHeading() {
    MonocularCameraObservations observations =
        new Frame(1, 2.0)
            .tags(0.1, 3, 4)
            .pose(PoseSolver.MULTI_TAG, ON_FIELD, 2, 3.0, 0)
            .pose(PoseSolver.MULTI_TAG_HEADING_CONSTRAINED, ON_FIELD, 2, 3.0, 0)
            .observations();

    List<VisionPoseObservation> accepted =
        filter.filter(observations, new ChassisVelocities(1.0, 0, 0), field);
    assertEquals(1, accepted.size(), "only the heading-constrained XY");
    assertEquals(Double.POSITIVE_INFINITY, accepted.get(0).stddevs().get(2, 0));
  }

  @Test
  public void testFastTurnFallsBackToTheTagsOnlyPose() {
    MonocularCameraObservations observations =
        new Frame(1, 2.0)
            .tags(0.1, 3, 4)
            .pose(PoseSolver.MULTI_TAG, ON_FIELD, 2, 3.0, 0)
            .pose(PoseSolver.MULTI_TAG_HEADING_CONSTRAINED, ON_FIELD, 2, 3.0, 0)
            .observations();

    List<VisionPoseObservation> accepted =
        filter.filter(observations, new ChassisVelocities(0, 0, Math.toRadians(800)), field);
    assertEquals(1, accepted.size());
    assertEquals(scaled(0.05, 3.0, 2), accepted.get(0).stddevs().get(0, 0), TOLERANCE);
    // Turning, so the theta gate fails too
    assertEquals(Double.POSITIVE_INFINITY, accepted.get(0).stddevs().get(2, 0));
  }

  @Test
  public void testSingleTagPosesNeedLowAmbiguityAndNeverSetHeading() {
    MonocularCameraObservations ambiguous =
        new Frame(1, 2.0)
            .tags(0.6, 3)
            .pose(PoseSolver.SINGLE_TAG, ON_FIELD, 1, 2.0, 0.6)
            .observations();
    assertEquals(List.of(), filter.filter(ambiguous, STILL, field));

    MonocularCameraObservations clear =
        new Frame(2, 3.0)
            .tags(0.1, 3)
            .pose(PoseSolver.SINGLE_TAG, ON_FIELD, 1, 2.0, 0.1)
            .observations();
    List<VisionPoseObservation> accepted = filter.filter(clear, STILL, field);
    assertEquals(1, accepted.size());
    assertEquals(scaled(0.05, 2.0, 1), accepted.get(0).stddevs().get(0, 0), TOLERANCE);
    assertEquals(Double.POSITIVE_INFINITY, accepted.get(0).stddevs().get(2, 0));
  }

  @Test
  public void testFarOffFieldAndRepeatedPosesAreDropped() {
    Pose3d offField = new Pose3d(-2, 4, 0, Rotation3d.ZERO);
    assertEquals(
        List.of(),
        filter.filter(
            new Frame(1, 2.0)
                .tags(0.1, 3, 4)
                .pose(PoseSolver.MULTI_TAG, offField, 2, 3.0, 0)
                .observations(),
            STILL,
            field));
    assertEquals(
        List.of(),
        filter.filter(
            new Frame(2, 2.5)
                .tags(0.1, 3, 4)
                .pose(PoseSolver.MULTI_TAG, ON_FIELD, 2, 11.0, 0)
                .observations(),
            STILL,
            field),
        "tags past 10 m");

    MonocularCameraObservations good =
        new Frame(3, 3.0)
            .tags(0.1, 3, 4)
            .pose(PoseSolver.MULTI_TAG, ON_FIELD, 2, 3.0, 0)
            .observations();
    assertEquals(1, filter.filter(good, STILL, field).size());
    assertEquals(List.of(), filter.filter(good, STILL, field), "no newer than the last accepted");
  }

  @Test
  public void testEveryFrameOfACycleIsWeighed() {
    Frame first = new Frame(1, 2.0).tags(0.1, 3, 4).pose(PoseSolver.MULTI_TAG, ON_FIELD, 2, 3.0, 0);
    Frame second =
        new Frame(2, 2.02).tags(0.1, 3, 4).pose(PoseSolver.MULTI_TAG, ON_FIELD, 2, 3.0, 0);
    first.frames.addAll(second.frames);
    first.fiducials.addAll(second.fiducials);
    first.poses.addAll(second.poses);

    List<VisionPoseObservation> accepted = filter.filter(first.observations(), STILL, field);
    assertEquals(2, accepted.size());
    assertEquals(2.0, accepted.get(0).timestamp());
    assertEquals(2.02, accepted.get(1).timestamp());
  }

  private static PoseObservation pose(
      PoseSolver solver,
      double timestamp,
      Pose3d robotPose,
      int tagCount,
      double distance,
      double ambiguity) {
    return new PoseObservation(
        1, timestamp, solver, robotPose, tagCount, distance, 1, 0, ambiguity, 0, 0, 0, 0);
  }

  private static PoseObservation multiTag(Pose3d robotPose, int tagCount, double distance) {
    return pose(PoseSolver.MULTI_TAG, 2.0, robotPose, tagCount, distance, 0);
  }

  private static PoseObservation headingConstrained(double timestamp, double distance) {
    return pose(PoseSolver.MULTI_TAG_HEADING_CONSTRAINED, timestamp, ON_FIELD, 2, distance, 0);
  }

  /**
   * Runs one frame with the given poses and two tags of the given ambiguity through a new filter
   */
  private List<VisionPoseObservation> accept(
      ChassisVelocities velocities, double tagAmbiguity, PoseObservation... poses) {
    Frame frame = new Frame(1, 2.0).tags(tagAmbiguity, 3, 4);
    frame.poses.addAll(List.of(poses));
    return new VisionPoseFilter(VisionConfig.DEFAULT, STD_DEVS)
        .filter(frame.observations(), velocities, field);
  }

  private List<VisionPoseObservation> accept(PoseObservation... poses) {
    return accept(STILL, 0.1, poses);
  }

  @Test
  public void testUnusableTagsOnlyPosesAreDropped() {
    assertEquals(0, accept(pose(PoseSolver.MULTI_TAG, 0.0, ON_FIELD, 2, 3, 0)).size(), "no time");
    assertEquals(0, accept(multiTag(ON_FIELD, 0, 3)).size(), "no tags");
    assertEquals(0, accept(multiTag(ON_FIELD, 2, 0)).size(), "no distance");
    for (Pose3d off :
        new Pose3d[] {
          new Pose3d(17.1, 4, 0, Rotation3d.ZERO),
          new Pose3d(5, -0.6, 0, Rotation3d.ZERO),
          new Pose3d(5, 8.6, 0, Rotation3d.ZERO)
        }) {
      assertEquals(0, accept(multiTag(off, 2, 3)).size(), off.toString());
    }
    assertEquals(
        1,
        accept(multiTag(new Pose3d(16.9, 8.4, 0, Rotation3d.ZERO), 2, 3)).size(),
        "inside the border margin");
    assertEquals(
        0,
        accept(pose(PoseSolver.SINGLE_TAG, 2.0, ON_FIELD, 1, 3, -1)).size(),
        "Limelight reports -1 when it has no ambiguity");
  }

  @Test
  public void testThetaGateNeedsAStillRobotAndClearTags() {
    double inf = Double.POSITIVE_INFINITY;
    assertNotEquals(inf, accept(multiTag(ON_FIELD, 2, 3)).get(0).stddevs().get(2, 0));
    assertEquals(
        inf,
        accept(new ChassisVelocities(0, 1.0, 0), 0.1, multiTag(ON_FIELD, 2, 3))
            .get(0)
            .stddevs()
            .get(2, 0),
        "strafing");
    assertEquals(
        inf,
        accept(new ChassisVelocities(0, 0, 0.1), 0.1, multiTag(ON_FIELD, 2, 3))
            .get(0)
            .stddevs()
            .get(2, 0),
        "turning");
    assertEquals(
        inf,
        accept(STILL, 0.5, multiTag(ON_FIELD, 2, 3)).get(0).stddevs().get(2, 0),
        "ambiguous tags");
  }

  @Test
  public void testHeadingConstrainedPoseAloneSetsOnlyXY() {
    List<VisionPoseObservation> accepted = accept(headingConstrained(2.0, 3));
    assertEquals(1, accepted.size());
    assertEquals(Double.POSITIVE_INFINITY, accepted.get(0).stddevs().get(2, 0));

    // An unusable tags-only pose beside it adds nothing
    assertEquals(1, accept(headingConstrained(2.0, 3), multiTag(ON_FIELD, 0, 3)).size());
  }

  @Test
  public void testUnusableHeadingConstrainedPoseFallsBackToTagsOnly() {
    for (PoseObservation unusable :
        new PoseObservation[] {headingConstrained(0.0, 3), headingConstrained(2.0, 20)}) {
      List<VisionPoseObservation> accepted = accept(unusable, multiTag(ON_FIELD, 2, 3));
      assertEquals(1, accepted.size());
      assertEquals(
          scaled(0.05, 3.0, 2), accepted.get(0).stddevs().get(0, 0), TOLERANCE, "tags-only XY");
    }
  }
}
