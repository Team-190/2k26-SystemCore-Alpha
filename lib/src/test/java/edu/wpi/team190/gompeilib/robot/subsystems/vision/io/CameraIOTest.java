package edu.wpi.team190.gompeilib.robot.subsystems.vision.io;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.Mockito.mock;

import com.fasterxml.jackson.databind.ObjectMapper;
import com.limelightvision.FiducialTarget;
import com.limelightvision.Limelight;
import com.limelightvision.PoseEstimateType;
import java.util.List;
import java.util.Map;
import org.junit.jupiter.api.Test;
import org.msgpack.jackson.dataformat.MessagePackFactory;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;

public class CameraIOTest {

  private static class DummyCameraIO implements CameraIO {}

  @Test
  public void testDefaultIO() {
    DummyCameraIO io = new DummyCameraIO();
    assertEquals("", io.getName());

    CameraIO.GompeiVisionIOInputs gompeiInputs = new CameraIO.GompeiVisionIOInputs();
    CameraIO.LimelightIOInputs limelightInputs = new CameraIO.LimelightIOInputs();

    // Default no-ops
    io.updateInputs(gompeiInputs);
    io.updateInputs(limelightInputs);
    io.setCameraPose(new Pose3d());
    io.setRobotOrientation(0, 0);
    io.setSharedRobotOrientation(0, 0);
    io.setRobotOrientation(
        org.wpilib.units.Units.Degrees.of(0), org.wpilib.units.Units.DegreesPerSecond.of(0));
    io.setSharedRobotOrientation(
        org.wpilib.units.Units.Degrees.of(0), org.wpilib.units.Units.DegreesPerSecond.of(0));
    io.setThrottle(0);
    io.setIMUMode(com.limelightvision.IMUMode.INTERNAL_EXTERNAL_ASSIST);
    for (int mode = -1; mode <= 5; mode++) {
      io.setIMUMode(mode);
    }
    io.setIMUAssistAlpha(0.001);
    io.setRewindEnabled(false);
    io.triggerRewindCapture(0);
    io.triggerRewindCapture(org.wpilib.units.Units.Seconds.of(0));
    io.flush();

    assertNotNull(gompeiInputs);
    assertNotNull(limelightInputs);
  }

  @Test
  public void testPoseEstimateRecord() throws Exception {
    // Default constructor
    CameraIO.PoseEstimate defaultEst = new CameraIO.PoseEstimate();
    assertEquals(Pose2d.ZERO, defaultEst.pose());
    assertEquals(0.0, defaultEst.timestampSeconds());
    assertEquals(0.0, defaultEst.latency());
    assertEquals(0, defaultEst.tagCount());
    assertEquals(0.0, defaultEst.tagSpan());
    assertEquals(0.0, defaultEst.avgTagDist());
    assertEquals(0.0, defaultEst.avgTagArea());
    assertFalse(defaultEst.isMegaTag2());

    // Custom constructor
    Pose2d pose = new Pose2d();
    CameraIO.PoseEstimate customEst =
        new CameraIO.PoseEstimate(pose, 1.23, 4.56, 1, 2.0, 3.0, 4.0, true);

    assertEquals(pose, customEst.pose());
    assertEquals(1.23, customEst.timestampSeconds());
    assertEquals(4.56, customEst.latency());
    assertEquals(1, customEst.tagCount());
    assertEquals(2.0, customEst.tagSpan());
    assertEquals(3.0, customEst.avgTagDist());
    assertEquals(4.0, customEst.avgTagArea());
    assertTrue(customEst.isMegaTag2());

    // com.limelightvision.PoseEstimate constructor
    com.limelightvision.PoseEstimate emptyLlEst = new com.limelightvision.PoseEstimate();
    CameraIO.PoseEstimate emptyConverted = new CameraIO.PoseEstimate(emptyLlEst);
    assertEquals(Pose2d.ZERO, emptyConverted.pose());
    assertEquals(0, CameraIO.RawFiducial.of(emptyLlEst).length);
    assertEquals(0, CameraIO.RawFiducial.of(null).length);

    // Received at 10.02 s with 20 ms of latency, so captured at 10 s
    byte[] frame =
        new ObjectMapper(new MessagePackFactory())
            .writeValueAsBytes(
                Map.of(
                    "cl", 15.0,
                    "tl", 5.0,
                    "botpose_orb_wpiblue", new double[] {1.0, 2.0, 0, 0, 0, 0},
                    "botpose_tagcount", 1,
                    "botpose_span", 30.0,
                    "botpose_avgdist", 40.0,
                    "botpose_avgarea", 50.0,
                    "Fiducial", List.of(Map.of("fID", 1))));
    com.limelightvision.PoseEstimate llEst =
        new Limelight("limelight-test")
            .getPoseEstimate(
                PoseEstimateType.MT2_WPIBLUE, Limelight.decode(frame, 10_020_000_000L));

    CameraIO.PoseEstimate llConverted = new CameraIO.PoseEstimate(llEst);

    assertEquals(new Pose2d(1.0, 2.0, Rotation2d.ZERO), llConverted.pose());
    assertEquals(10.0, llConverted.timestampSeconds(), 1e-9);
    assertEquals(20.0, llConverted.latency());
    assertEquals(1, llConverted.tagCount());
    assertEquals(30.0, llConverted.tagSpan());
    assertEquals(40.0, llConverted.avgTagDist());
    assertEquals(50.0, llConverted.avgTagArea());
    CameraIO.RawFiducial[] llFiducials = CameraIO.RawFiducial.of(llEst);
    assertEquals(1, llFiducials.length);
    assertEquals(1, llFiducials[0].id());
    assertTrue(llConverted.isMegaTag2());

    // Record properties
    assertNotNull(customEst.toString());
    assertEquals(customEst.hashCode(), customEst.hashCode());
    assertEquals(customEst, customEst);
    assertNotEquals(customEst, defaultEst);
  }

  @Test
  public void testRawFiducialRecord() throws Exception {
    CameraIO.RawFiducial defaultFid = new CameraIO.RawFiducial();
    assertEquals(0, defaultFid.id());
    assertEquals(0.0, defaultFid.txnc());
    assertEquals(0.0, defaultFid.tync());
    assertEquals(0.0, defaultFid.ta());
    assertEquals(0.0, defaultFid.distToCamera());
    assertEquals(0.0, defaultFid.distToRobot());
    assertEquals(0.0, defaultFid.ambiguity());

    CameraIO.RawFiducial customFid = new CameraIO.RawFiducial(2, 1.0, 2.0, 3.0, 4.0, 5.0, 0.5);
    assertEquals(2, customFid.id());
    assertEquals(1.0, customFid.txnc());
    assertEquals(2.0, customFid.tync());
    assertEquals(3.0, customFid.ta());
    assertEquals(4.0, customFid.distToCamera());
    assertEquals(5.0, customFid.distToRobot());
    assertEquals(0.5, customFid.ambiguity());

    // Limelight constructor
    Map<String, Object> tag =
        Map.of(
            "fID", 3,
            "tx_nocross", 1.1,
            "ty_nocross", 2.2,
            "ta", 3.3,
            "ambig", 0.6,
            "t6t_cs", new double[] {0, 0, 4.4, 0, 0, 0},
            "t6t_rs", new double[] {0, 0, 5.5, 0, 0, 0});
    byte[] frame =
        new ObjectMapper(new MessagePackFactory())
            .writeValueAsBytes(Map.of("Fiducial", List.of(tag)));
    FiducialTarget llFid = Limelight.decode(frame).fiducialTargets[0];

    CameraIO.RawFiducial converted = new CameraIO.RawFiducial(llFid);
    assertEquals(3, converted.id());
    assertEquals(1.1, converted.txnc());
    assertEquals(2.2, converted.tync());
    assertEquals(3.3, converted.ta());
    assertEquals(4.4, converted.distToCamera());
    assertEquals(5.5, converted.distToRobot());
    assertEquals(0.6, converted.ambiguity());

    assertNotNull(customFid.toString());
    assertEquals(customFid.hashCode(), customFid.hashCode());
    assertEquals(customFid, customFid);
  }

  @Test
  public void testRawDetectionRecord() {
    CameraIO.RawDetection defaultDet = new CameraIO.RawDetection();
    assertEquals(0, defaultDet.classId());
    assertEquals(0.0, defaultDet.txnc());
    assertEquals(0.0, defaultDet.tync());
    assertEquals(0.0, defaultDet.ta());
    assertEquals(0.0, defaultDet.corner0_X());
    assertEquals(0.0, defaultDet.corner0_Y());

    CameraIO.RawDetection customDet =
        new CameraIO.RawDetection(1, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0, 10.0, 11.0, 12.0);
    assertEquals(1, customDet.classId());
    assertEquals(2.0, customDet.txnc());
    assertEquals(3.0, customDet.tync());
    assertEquals(4.0, customDet.ta());
    assertEquals(5.0, customDet.corner0_X());
    assertEquals(6.0, customDet.corner0_Y());
    assertEquals(7.0, customDet.corner1_X());
    assertEquals(8.0, customDet.corner1_Y());
    assertEquals(9.0, customDet.corner2_X());
    assertEquals(10.0, customDet.corner2_Y());
    assertEquals(11.0, customDet.corner3_X());
    assertEquals(12.0, customDet.corner3_Y());

    assertNotNull(customDet.toString());
    assertEquals(customDet.hashCode(), customDet.hashCode());
    assertEquals(customDet, customDet);
  }

  @Test
  public void testLimelightEstimateWithoutAPoseOrTags() {
    // A Limelight estimate whose pose and tag array were never filled in
    com.limelightvision.PoseEstimate blank = mock(com.limelightvision.PoseEstimate.class);
    assertNull(blank.pose);
    assertNull(blank.rawFiducials);

    assertEquals(Pose2d.ZERO, new CameraIO.PoseEstimate(blank).pose());
    assertEquals(0, CameraIO.RawFiducial.of(blank).length);
  }
}
