package edu.wpi.team190.gompeilib.io.camera.monocular.interfaces;

import edu.wpi.team190.gompeilib.io.camera.monocular.config.CameraPipeline;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.MonocularCameraObservations;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.MonocularCameraTelemetry.MonocularCameraStatus;
import java.util.List;
import org.wpilib.math.geometry.Pose3d;

/**
 * Decodes a device's raw frames into observations. Pure, so log replay decodes logged frames the
 * same way the robot did, with whatever decoding code is current.
 */
@FunctionalInterface
public interface FrameDecoder {
  /**
   * Decodes raw frames.
   *
   * @param status the camera's status, holding its raw frames as the IO logged them
   * @param robotToCamera the camera's pose in robot space
   * @param pipelines the camera's pipelines, for frames that carry only a pipeline index
   * @return everything observed in the frames, oldest first
   */
  MonocularCameraObservations decode(
      MonocularCameraStatus status, Pose3d robotToCamera, List<CameraPipeline> pipelines);
}
