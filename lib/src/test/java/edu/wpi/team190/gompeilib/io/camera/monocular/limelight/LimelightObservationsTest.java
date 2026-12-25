package edu.wpi.team190.gompeilib.io.camera.monocular.limelight;

import static org.junit.jupiter.api.Assertions.*;

import com.fasterxml.jackson.databind.ObjectMapper;
import com.limelightvision.Limelight;
import com.limelightvision.LimelightResults;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.DetectionObservation;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.FiducialObservation;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.FrameObservation;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.MonocularCameraObservations;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.PipelineType;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.PoseObservation;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.PoseSolver;
import java.util.List;
import java.util.Map;
import org.junit.jupiter.api.Test;
import org.msgpack.jackson.dataformat.MessagePackFactory;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;

public class LimelightObservationsTest {
  private static final double[][] CORNERS = {{10, 20}, {30, 20}, {30, 40}, {10, 40}};

  private static byte[] pack(Map<String, Object> frame) throws Exception {
    return new ObjectMapper(new MessagePackFactory()).writeValueAsBytes(frame);
  }

  /** Frames as LimelightLib hands them over, received at the given time */
  private static LimelightResults[] received(double receiveSeconds, byte[]... frames) {
    LimelightResults[] results = new LimelightResults[frames.length];
    for (int i = 0; i < frames.length; i++) {
      results[i] = Limelight.decode(frames[i], (long) (receiveSeconds * 1e9));
    }
    return results;
  }

  private static MonocularCameraObservations observe(LimelightResults... results) {
    return LimelightObservations.of(results, Pose3d.ZERO);
  }

  private static byte[] fiducialFrame() throws Exception {
    return pack(
        Map.ofEntries(
            Map.entry("v", 1),
            Map.entry("fidx", 12),
            Map.entry("cl", 10.0),
            Map.entry("tl", 15.0),
            Map.entry("pID", 0),
            Map.entry("pTYPE", "pipe_fiducial"),
            Map.entry("codepipeline", 1),
            Map.entry("botpose_wpiblue", new double[] {4, 2, 0, 0, 0, 90}),
            Map.entry("botpose_orb_wpiblue", new double[] {4.1, 2.1, 0, 0, 0, 91}),
            Map.entry("botpose_tagcount", 2),
            Map.entry("botpose_span", 1.5),
            Map.entry("botpose_avgdist", 3.2),
            Map.entry("botpose_avgarea", 0.8),
            Map.entry("stdev_mt1", new double[] {0.1, 0.2, 0.3, 1, 2, 5}),
            Map.entry("stdev_mt2", new double[] {0.05, 0.06, 0, 0, 0, 0}),
            Map.entry(
                "Fiducial",
                List.of(
                    Map.of(
                        "fID", 7,
                        "tx_nocross", 4.0,
                        "ty_nocross", -1.0,
                        "ta", 0.5,
                        "ambig", 0.12,
                        "cnoise", 0.4,
                        "tiltsig", 2.5,
                        "pts", CORNERS,
                        // Limelight camera space: 0.5 m right, 0.25 m down, 3 m out
                        "t6t_cs", new double[] {0.5, 0.25, 3, 0, 0, 0})))));
  }

  @Test
  public void testFiducialFrameConverts() throws Exception {
    MonocularCameraObservations observations = observe(received(20.0, fiducialFrame()));

    assertEquals(1, observations.frames().length);
    FrameObservation frame = observations.frames()[0];
    assertEquals(12, frame.frameIndex());
    assertEquals(Pose3d.ZERO, frame.robotToCamera());
    // Received at 20 s, captured 25 ms earlier
    assertEquals(19.975, frame.timestampSeconds(), 1e-9);
    assertEquals(0.025, frame.latencySeconds(), 1e-9);
    assertEquals(0, frame.pipelineIndex());
    assertEquals(PipelineType.FIDUCIAL, frame.pipelineType());
    assertTrue(frame.pipelineOverrideActive());

    assertEquals(1, observations.fiducials().length);
    FiducialObservation tag = observations.fiducials()[0];
    assertEquals(7, tag.tagId());
    assertEquals(4.0, tag.txDegrees());
    assertEquals(-1.0, tag.tyDegrees());
    assertEquals(0.12, tag.ambiguity());
    assertEquals(0.4, tag.cornerNoisePixels());
    assertEquals(2.5, tag.tiltSigmaDegrees());
    assertEquals(new Translation2d(30, 40), tag.corners().corner2());
    // WPILib camera frame: 3 m out, 0.5 m right (-Y), 0.25 m down (-Z)
    assertEquals(new Translation3d(3, -0.5, -0.25), tag.cameraToTag().getTranslation());
    assertEquals(Math.sqrt(9 + 0.25 + 0.0625), tag.distanceMeters(), 1e-9);
  }

  @Test
  public void testBothMegaTagPosesConvert() throws Exception {
    MonocularCameraObservations observations = observe(received(20.0, fiducialFrame()));

    assertEquals(2, observations.poses().length);
    PoseObservation mt1 = observations.poses()[0];
    assertEquals(PoseSolver.MULTI_TAG, mt1.solver());
    assertEquals(4.0, mt1.robotPose().getX(), 1e-9);
    assertEquals(Math.PI / 2, mt1.robotPose().getRotation().getZ(), 1e-9);
    assertEquals(2, mt1.tagCount());
    assertEquals(1.5, mt1.tagSpanMeters());
    assertEquals(3.2, mt1.averageTagDistanceMeters());
    assertEquals(0.1, mt1.reportedStdDevX());
    assertEquals(0.2, mt1.reportedStdDevY());
    assertEquals(5, mt1.reportedStdDevYawDegrees());

    PoseObservation mt2 = observations.poses()[1];
    assertEquals(PoseSolver.MULTI_TAG_HEADING_CONSTRAINED, mt2.solver());
    assertEquals(4.1, mt2.robotPose().getX(), 1e-9);
    assertEquals(0.05, mt2.reportedStdDevX());
  }

  @Test
  public void testDetectorFrameConverts() throws Exception {
    byte[] frame =
        pack(
            Map.of(
                "v", 1,
                "fidx", 30,
                "pID", 1,
                "pTYPE", "pipe_neuraldetector",
                "Detector",
                    List.of(
                        Map.of(
                            "classID",
                            2,
                            "class",
                            "fuel",
                            "conf",
                            0.9,
                            "tID",
                            14,
                            "tx_nocross",
                            -6.0,
                            "ty_nocross",
                            2.0,
                            "ta",
                            3.0,
                            "pts",
                            CORNERS))));

    MonocularCameraObservations observations = observe(received(20.0, frame));

    assertEquals(PipelineType.OBJECT_DETECTION, observations.frames()[0].pipelineType());
    assertFalse(observations.frames()[0].pipelineOverrideActive());
    assertEquals(0, observations.fiducials().length);
    assertEquals(0, observations.poses().length);
    assertEquals(1, observations.detections().length);
    DetectionObservation detection = observations.detections()[0];
    assertEquals(30, detection.frameIndex());
    assertEquals(2, detection.classId());
    assertEquals(0.9, detection.confidence());
    assertEquals(14, detection.trackId());
    assertEquals(-6.0, detection.txDegrees());
    assertArrayEquals(new String[] {"fuel"}, observations.detectionClassNames());
  }

  @Test
  public void testFramesConvertInOrderAndBadFramesAreSkipped() throws Exception {
    byte[] first = pack(Map.of("v", 1, "fidx", 1, "pID", 0));
    byte[] second = pack(Map.of("v", 1, "fidx", 2, "pID", 0));
    MonocularCameraObservations observations =
        observe(received(20.0, first, new byte[] {(byte) 0xc1}, second));
    assertEquals(2, observations.frames().length);
    assertEquals(1, observations.frames()[0].frameIndex());
    assertEquals(2, observations.frames()[1].frameIndex());
  }

  @Test
  public void testNoFramesObserveNothing() {
    MonocularCameraObservations observations = observe();
    assertEquals(0, observations.frames().length);
    assertEquals(0, observations.fiducials().length);
    assertEquals(0, observations.poses().length);
    assertEquals(0, observations.detections().length);
    assertEquals(0, observations.detectionClassNames().length);
  }

  @Test
  public void testCameraSpaceRotationIsReexpressedInWpilibAxes() {
    // A tag turned about Limelight's Y axis, which points down, is turned the other way about
    // WPILib's Z axis, which points up
    Transform3d turned =
        LimelightConversions.toWpilibCameraTransform(
            new Pose3d(0, 0, 2, new Rotation3d(0, Math.toRadians(30), 0)));
    assertEquals(new Translation3d(2, 0, 0), turned.getTranslation());
    assertEquals(0, turned.getRotation().getX(), 1e-9);
    assertEquals(0, turned.getRotation().getY(), 1e-9);
    assertEquals(Math.toRadians(-30), turned.getRotation().getZ(), 1e-9);
    assertEquals(Transform3d.ZERO, LimelightConversions.toWpilibCameraTransform(Pose3d.ZERO));
  }

  private static byte[] singleTagFrame(int tagCount, boolean withTag) throws Exception {
    Map<String, Object> frame = new java.util.HashMap<>();
    frame.put("v", 1);
    frame.put("fidx", 3);
    frame.put("pID", 0);
    frame.put("botpose_wpiblue", new double[] {4, 2, 0, 0, 0, 0});
    frame.put("botpose_tagcount", tagCount);
    frame.put("botpose_avgdist", 2.0);
    if (withTag) {
      frame.put(
          "Fiducial",
          List.of(Map.of("fID", 7, "ambig", 0.3, "t6t_cs", new double[] {0, 0, 2, 0, 0, 0})));
    }
    return pack(frame);
  }

  @Test
  public void testSingleTagPoseCarriesItsTagsAmbiguity() throws Exception {
    PoseObservation[] poses = observe(received(20.0, singleTagFrame(1, true))).poses();
    assertEquals(1, poses.length, "no heading-constrained pose was sent");
    assertEquals(PoseSolver.SINGLE_TAG, poses[0].solver());
    assertEquals(0.3, poses[0].ambiguity());
    assertEquals(0.0, poses[0].reportedStdDevX(), "no std devs were sent");
  }

  @Test
  public void testSingleTagPoseWithoutItsTagHasNoAmbiguity() throws Exception {
    PoseObservation[] poses = observe(received(20.0, singleTagFrame(1, false))).poses();
    assertEquals(0.0, poses[0].ambiguity());
  }

  @Test
  public void testPoseFromNoTagsIsDropped() throws Exception {
    assertEquals(0, observe(received(20.0, singleTagFrame(0, false))).poses().length);
  }
}
