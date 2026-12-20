package edu.wpi.team190.gompeilib.io.camera.monocular.limelight;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.CameraMatrix;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.InternalIMUMode;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.LensModel;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.OpenCVDistortion;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.PipelineType;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Transform3d;

public class LimelightConversionsTest {
  @Test
  public void testLimelightReportsOpenCvDistortion() {
    assertEquals(LensModel.OPENCV, LimelightConversions.LENS_MODEL);
  }

  @Test
  public void testFiveCoefficientsBecomeBrownConrady() {
    OpenCVDistortion distortion =
        LimelightConversions.toOpenCVDistortion(new double[] {0.1, -0.2, 0.003, 0.004, 0.05});
    assertEquals(
        new OpenCVDistortion(0.1, -0.2, 0.003, 0.004, 0.05, 0, 0, 0, 0, 0, 0, 0, 0, 0), distortion);
  }

  @Test
  public void testNoReportedCoefficientsMeansNoDistortion() {
    assertEquals(OpenCVDistortion.NONE, LimelightConversions.toOpenCVDistortion(new double[0]));
  }

  @Test
  public void testUnsupportedDistortionLengthThrows() {
    assertThrows(
        IllegalArgumentException.class,
        () -> LimelightConversions.toOpenCVDistortion(new double[6]));
  }

  @Test
  public void testCameraMatrixConverts() {
    assertEquals(
        new CameraMatrix(800, 810, 640, 360, 0),
        LimelightConversions.toCameraMatrix(new double[] {800, 0, 640, 0, 810, 360, 0, 0, 1}));
  }

  @Test
  public void testNoReportedCameraMatrixIsUnreported() {
    assertEquals(CameraMatrix.UNREPORTED, LimelightConversions.toCameraMatrix(new double[0]));
  }

  @Test
  public void testEveryIMUModeRoundTrips() {
    for (InternalIMUMode mode : InternalIMUMode.values()) {
      assertEquals(
          mode,
          LimelightConversions.toInternalIMUMode(LimelightConversions.toLimelightIMUMode(mode)));
    }
  }

  @Test
  public void testPipelineTypeAliases() {
    assertEquals(PipelineType.FIDUCIAL, LimelightConversions.toPipelineType("pipe_apriltag"));
    assertEquals(PipelineType.FIDUCIAL, LimelightConversions.toPipelineType("pipe_aruco"));
    assertEquals(PipelineType.DRIVER, LimelightConversions.toPipelineType("Driver"));
    assertEquals(PipelineType.UNKNOWN, LimelightConversions.toPipelineType(null));
  }

  @Test
  public void testMissingCameraSpacePoseIsIdentity() {
    assertEquals(Transform3d.ZERO, LimelightConversions.toWpilibCameraTransform(null));
    assertEquals(Transform3d.ZERO, LimelightConversions.toWpilibCameraTransform(Pose3d.ZERO));
  }
}
