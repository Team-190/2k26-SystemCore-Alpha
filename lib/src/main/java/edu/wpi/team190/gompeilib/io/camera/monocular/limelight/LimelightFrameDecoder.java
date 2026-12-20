package edu.wpi.team190.gompeilib.io.camera.monocular.limelight;

import com.limelightvision.DetectorTarget;
import com.limelightvision.FiducialTarget;
import com.limelightvision.Limelight;
import com.limelightvision.LimelightResults;
import edu.wpi.team190.gompeilib.io.camera.monocular.config.CameraPipeline;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.DetectionObservation;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.FiducialObservation;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.FrameObservation;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.MonocularCameraObservations;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.MonocularCameraTelemetry.MonocularCameraStatus;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.PoseObservation;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.PoseSolver;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.TargetCorners;
import edu.wpi.team190.gompeilib.io.camera.monocular.interfaces.FrameDecoder;
import java.util.ArrayList;
import java.util.List;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Transform3d;

/**
 * Decodes Limelight's msgpack result frames. Each frame carries its own pipeline index and type, so
 * the camera's pipeline list isn't needed. Limelight solves the robot pose itself, using the camera
 * pose set on it, so the robot-to-camera pose isn't needed either.
 */
public final class LimelightFrameDecoder implements FrameDecoder {
  /** WPILib 2027 NetworkTables timestamps are nanoseconds */
  static final double NT_TICKS_PER_SECOND = 1e9;

  /** Indices into Limelight's reported standard deviations [x, y, z, roll, pitch, yaw] */
  private static final int STD_DEV_X = 0;

  private static final int STD_DEV_Y = 1;
  private static final int STD_DEV_YAW = 5;

  @Override
  public MonocularCameraObservations decode(
      MonocularCameraStatus status, Pose3d robotToCamera, List<CameraPipeline> pipelines) {
    List<FrameObservation> frames = new ArrayList<>();
    List<FiducialObservation> fiducials = new ArrayList<>();
    List<PoseObservation> poses = new ArrayList<>();
    List<DetectionObservation> detections = new ArrayList<>();
    List<String> classNames = new ArrayList<>();

    for (int i = 0; i < status.frames.length; i++) {
      LimelightResults results =
          Limelight.decode(
              status.frames[i], (long) (status.receiveTimestamps[i] * NT_TICKS_PER_SECOND));
      if (!results.error.isEmpty()) {
        continue;
      }
      double latencySeconds = (results.captureLatencyMillis + results.targetingLatencyMillis) / 1e3;
      double timestamp = results.receiveTimestampSeconds - latencySeconds;
      long frameIndex = results.frameIndex;
      frames.add(
          new FrameObservation(
              frameIndex,
              timestamp,
              latencySeconds,
              results.pipelineIndex,
              LimelightConversions.toPipelineType(results.pipelineType),
              results.pipelineConfigurationOverrideActive,
              robotToCamera));

      for (FiducialTarget target : results.fiducialTargets) {
        fiducials.add(
            new FiducialObservation(
                frameIndex,
                timestamp,
                target.fiducialId,
                target.txDegreesNoCrosshair,
                target.tyDegreesNoCrosshair,
                target.targetAreaPercent,
                target.ambiguity,
                LimelightConversions.toWpilibCameraTransform(target.targetPoseCameraSpace),
                Transform3d.ZERO,
                target.getDistanceToCamera(),
                TargetCorners.of(target.corners),
                target.cornerNoisePixels,
                target.tiltSigmaDegrees));
      }

      addPose(
          poses,
          frameIndex,
          timestamp,
          results,
          results.robotPoseMT1WpiBlue,
          results.reportedTagCount > 1 ? PoseSolver.MULTI_TAG : PoseSolver.SINGLE_TAG,
          results.stdDevsMT1);
      addPose(
          poses,
          frameIndex,
          timestamp,
          results,
          results.robotPoseMT2WpiBlue,
          PoseSolver.MULTI_TAG_HEADING_CONSTRAINED,
          results.stdDevsMT2);

      for (DetectorTarget target : results.detectorTargets) {
        detections.add(
            new DetectionObservation(
                frameIndex,
                timestamp,
                target.classId,
                target.confidence,
                target.txDegreesNoCrosshair,
                target.tyDegreesNoCrosshair,
                target.targetAreaPercent,
                target.trackId,
                TargetCorners.of(target.corners)));
        classNames.add(target.className);
      }
    }

    return new MonocularCameraObservations(
        frames.toArray(FrameObservation[]::new),
        fiducials.toArray(FiducialObservation[]::new),
        poses.toArray(PoseObservation[]::new),
        detections.toArray(DetectionObservation[]::new),
        classNames.toArray(String[]::new));
  }

  private static void addPose(
      List<PoseObservation> poses,
      long frameIndex,
      double timestamp,
      LimelightResults results,
      Pose3d robotPose,
      PoseSolver solver,
      double[] stdDevs) {
    // Limelight reports an all-zero pose when it solved none; LimelightLib never gives null
    if (robotPose.equals(Pose3d.ZERO) || results.reportedTagCount == 0) {
      return;
    }
    double ambiguity =
        solver == PoseSolver.SINGLE_TAG && results.fiducialTargets.length > 0
            ? results.fiducialTargets[0].ambiguity
            : 0.0;
    poses.add(
        new PoseObservation(
            frameIndex,
            timestamp,
            solver,
            robotPose,
            results.reportedTagCount,
            results.avgTagDistanceMeters,
            results.avgTagAreaPercent,
            results.tagSpanMeters,
            ambiguity,
            0.0,
            // LimelightLib always gives six entries, zeros when the frame had none
            stdDevs[STD_DEV_X],
            stdDevs[STD_DEV_Y],
            stdDevs[STD_DEV_YAW]));
  }
}
