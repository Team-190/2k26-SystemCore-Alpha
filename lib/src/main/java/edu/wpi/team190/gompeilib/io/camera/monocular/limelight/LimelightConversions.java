package edu.wpi.team190.gompeilib.io.camera.monocular.limelight;

import com.limelightvision.DownscaleOverride;
import com.limelightvision.IMUMode;
import com.limelightvision.LEDMode;
import com.limelightvision.PipelineConfigurationOverrideState;
import com.limelightvision.SharedMapState;
import com.limelightvision.Status;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.CameraMatrix;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.FrameDecodeStatus;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.InternalIMUMode;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.LensModel;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.OpenCVDistortion;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.PipelineOverrideState;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.PipelineType;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.SharedFieldMapState;
import edu.wpi.team190.gompeilib.io.camera.monocular.outputs.CameraLEDMode;
import edu.wpi.team190.gompeilib.io.camera.monocular.outputs.TagDownscale;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.linalg.MatBuilder;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N3;
import org.wpilib.math.util.Nat;

/** Pure conversions between GompeiLib's camera types and Limelight's types */
public final class LimelightConversions {
  /** The distortion model Limelight reports: OpenCV pinhole coefficients */
  public static final LensModel LENS_MODEL = LensModel.OPENCV;

  /**
   * Maps Limelight camera space (X right, Y down, Z out of the lens) to WPILib's camera frame (X
   * out of the lens, Y left, Z up)
   */
  private static final Matrix<N3, N3> LIMELIGHT_TO_WPILIB =
      MatBuilder.fill(Nat.N3(), Nat.N3(), 0, 0, 1, -1, 0, 0, 0, -1, 0);

  private LimelightConversions() {}

  /**
   * Converts a reported frame decode status.
   *
   * @param status the Limelight frame decode status
   * @return the frame decode status
   */
  public static final FrameDecodeStatus toFrameDecodeStatus(Status status) {
    return switch (status) {
      case NO_DATA -> FrameDecodeStatus.NO_DATA;
      case DECODE_ERROR -> FrameDecodeStatus.ERROR;
      case OK -> FrameDecodeStatus.OK;
      case STALE -> FrameDecodeStatus.STALE;
    };
  }

  /**
   * Converts a reported IMU mode
   *
   * @param imuMode the Limelight IMU mode
   * @return the IMU mode
   */
  public static final InternalIMUMode toInternalIMUMode(IMUMode imuMode) {
    return switch (imuMode) {
      case UNKNOWN -> InternalIMUMode.UNKNOWN;
      case EXTERNAL -> InternalIMUMode.EXTERNAL;
      case EXTERNAL_SEED_INTERNAL -> InternalIMUMode.EXTERNAL_SEED_INTERNAL;
      case INTERNAL -> InternalIMUMode.INTERNAL;
      case INTERNAL_EXTERNAL_ASSIST -> InternalIMUMode.INTERNAL_EXTERNAL_ASSIST;
      case INTERNAL_MT1_ASSIST -> InternalIMUMode.INTERNAL_SINGLE_TAG_ASSIST;
    };
  }

  /**
   * Converts an IMU mode to command.
   *
   * @param imuMode the IMU mode
   * @return the Limelight IMU mode
   */
  public static final IMUMode toLimelightIMUMode(InternalIMUMode imuMode) {
    return switch (imuMode) {
      case UNKNOWN -> IMUMode.UNKNOWN;
      case EXTERNAL -> IMUMode.EXTERNAL;
      case EXTERNAL_SEED_INTERNAL -> IMUMode.EXTERNAL_SEED_INTERNAL;
      case INTERNAL -> IMUMode.INTERNAL;
      case INTERNAL_EXTERNAL_ASSIST -> IMUMode.INTERNAL_EXTERNAL_ASSIST;
      case INTERNAL_SINGLE_TAG_ASSIST -> IMUMode.INTERNAL_MT1_ASSIST;
    };
  }

  /**
   * Converts a reported pipeline type, such as {@code pipe_fiducial}. Matches on the type's
   * distinguishing word, since Limelight does not publish the full list of type strings.
   *
   * @param pipelineType the type Limelight reports
   * @return the pipeline type, or {@link PipelineType#UNKNOWN}
   */
  public static final PipelineType toPipelineType(String pipelineType) {
    if (pipelineType == null) {
      return PipelineType.UNKNOWN;
    }
    String type = pipelineType.toLowerCase();
    if (type.contains("fiducial") || type.contains("apriltag") || type.contains("aruco")) {
      return PipelineType.FIDUCIAL;
    } else if (type.contains("detector")) {
      return PipelineType.OBJECT_DETECTION;
    } else if (type.contains("classifier")) {
      return PipelineType.CLASSIFIER;
    } else if (type.contains("counter")) {
      return PipelineType.COUNTER;
    } else if (type.contains("ocr")) {
      return PipelineType.OCR;
    } else if (type.contains("barcode")) {
      return PipelineType.BARCODE;
    } else if (type.contains("python")) {
      return PipelineType.SCRIPT;
    } else if (type.contains("retro")) {
      return PipelineType.RETROREFLECTIVE;
    } else if (type.contains("color")) {
      return PipelineType.COLOR;
    } else if (type.contains("viewfinder") || type.contains("driver")) {
      return PipelineType.DRIVER;
    }
    return PipelineType.UNKNOWN;
  }

  /**
   * Converts a reported pipeline override state.
   *
   * @param state the Limelight state
   * @return the override state
   */
  public static final PipelineOverrideState toPipelineOverrideState(
      PipelineConfigurationOverrideState state) {
    return switch (state) {
      case OFF -> PipelineOverrideState.OFF;
      case ACTIVE -> PipelineOverrideState.ACTIVE;
      case FORCED_OFF -> PipelineOverrideState.FORCED_OFF;
      case NO_STRING -> PipelineOverrideState.NO_CONFIGURATION;
      case PARSE_ERROR -> PipelineOverrideState.PARSE_ERROR;
      case UNKNOWN -> PipelineOverrideState.UNKNOWN;
    };
  }

  /**
   * Converts a reported shared field map state.
   *
   * @param state the Limelight state
   * @return the field map state
   */
  public static final SharedFieldMapState toSharedFieldMapState(SharedMapState state) {
    return switch (state) {
      case OFF -> SharedFieldMapState.OFF;
      case ACTIVE -> SharedFieldMapState.ACTIVE;
      case PARSE_ERROR -> SharedFieldMapState.PARSE_ERROR;
      case UNKNOWN -> SharedFieldMapState.UNKNOWN;
    };
  }

  /**
   * Converts an LED mode to command.
   *
   * @param mode the LED mode
   * @return the Limelight LED mode
   */
  public static final LEDMode toLimelightLEDMode(CameraLEDMode mode) {
    return switch (mode) {
      case PIPELINE_CONTROL -> LEDMode.PIPELINE_CONTROL;
      case OFF -> LEDMode.FORCE_OFF;
      case BLINK -> LEDMode.FORCE_BLINK;
      case ON -> LEDMode.FORCE_ON;
    };
  }

  /**
   * Converts a fiducial downscale to command.
   *
   * @param downscale the downscale
   * @return the Limelight downscale
   */
  public static final DownscaleOverride toLimelightDownscale(TagDownscale downscale) {
    return switch (downscale) {
      case PIPELINE_CONTROL -> DownscaleOverride.PIPELINE_CONTROL;
      case X1 -> DownscaleOverride.X1;
      case X1_5 -> DownscaleOverride.X1_5;
      case X2 -> DownscaleOverride.X2;
      case X3 -> DownscaleOverride.X3;
      case X4 -> DownscaleOverride.X4;
    };
  }

  /**
   * Converts a pose in Limelight camera space (X right, Y down, Z out of the lens) to a transform
   * in WPILib's camera frame (X out of the lens, Y left, Z up). The rotation is re-expressed in
   * WPILib's axes by the same change of basis as the translation.
   *
   * @param cameraSpace the pose Limelight reports, such as a fiducial's {@code
   *     targetPoseCameraSpace}
   * @return the camera-to-target transform, or identity if Limelight reported none
   */
  public static final Transform3d toWpilibCameraTransform(Pose3d cameraSpace) {
    if (cameraSpace == null || cameraSpace.equals(Pose3d.ZERO)) {
      return Transform3d.ZERO;
    }
    Translation3d t = cameraSpace.getTranslation();
    Translation3d translation = new Translation3d(t.getZ(), -t.getX(), -t.getY());
    Matrix<N3, N3> rotation =
        LIMELIGHT_TO_WPILIB
            .times(cameraSpace.getRotation().toMatrix())
            .times(LIMELIGHT_TO_WPILIB.transpose());
    return new Transform3d(translation, new Rotation3d(rotation));
  }

  /**
   * Converts a reported camera matrix.
   *
   * @param reported {@code CameraIntrinsics.cameraMatrix} as Limelight reports it, row-major
   * @return the camera matrix, or {@link CameraMatrix#UNREPORTED} if Limelight reports none
   * @throws IllegalArgumentException if the reported matrix is not a camera matrix
   */
  public static final CameraMatrix toCameraMatrix(double[] reported) {
    return reported.length == 0 ? CameraMatrix.UNREPORTED : CameraMatrix.fromRowMajor(reported);
  }

  /**
   * Converts reported distortion coefficients. Limelight reports {@link #LENS_MODEL} distortion.
   *
   * @param reported {@code CameraIntrinsics.distortionCoefficients} as Limelight reports them
   * @return the distortion
   * @throws IllegalArgumentException if Limelight reports a length OpenCV does not accept
   */
  public static final OpenCVDistortion toOpenCVDistortion(double[] reported) {
    return OpenCVDistortion.fromCoefficients(reported);
  }
}
