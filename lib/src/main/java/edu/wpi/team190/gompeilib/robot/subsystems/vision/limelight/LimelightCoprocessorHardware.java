package edu.wpi.team190.gompeilib.robot.subsystems.vision.limelight;

import com.limelightvision.FieldMap;
import edu.wpi.team190.gompeilib.io.camera.coprocessor.interfaces.CoprocessorIO;
import edu.wpi.team190.gompeilib.io.camera.coprocessor.limelight.CoprocessorIOLimelight;
import edu.wpi.team190.gompeilib.io.camera.coprocessor.sim.CoprocessorIOSim;
import edu.wpi.team190.gompeilib.io.camera.monocular.limelight.LimelightModel;
import edu.wpi.team190.gompeilib.io.camera.monocular.limelight.MonocularCameraIOLimelight;
import edu.wpi.team190.gompeilib.io.camera.monocular.limelight.MonocularCameraIOLimelightSim;
import edu.wpi.team190.gompeilib.robot.subsystems.vision.VisionCoprocessorHardware;
import java.util.function.Supplier;
import org.wpilib.math.geometry.Pose3d;

/** Builds the hardware of a Limelight of any model; each model's builder delegates here. */
final class LimelightCoprocessorHardware {
  private LimelightCoprocessorHardware() {}

  static VisionCoprocessorHardware create(LimelightModel model) {
    return new VisionCoprocessorHardware(
        CoprocessorIOLimelight.FACTORY, MonocularCameraIOLimelight.factory(model));
  }

  static VisionCoprocessorHardware sim(
      LimelightModel model, FieldMap fieldMap, Supplier<Pose3d> robotPose) {
    return new VisionCoprocessorHardware(
        CoprocessorIOSim.FACTORY,
        MonocularCameraIOLimelightSim.factory(model, fieldMap, robotPose));
  }

  static VisionCoprocessorHardware replay(LimelightModel model) {
    return new VisionCoprocessorHardware(
        CoprocessorIO.REPLAY_FACTORY, MonocularCameraIOLimelight.replayFactory(model));
  }
}
