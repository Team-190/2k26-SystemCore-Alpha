package edu.wpi.team190.gompeilib.robot.subsystems.vision.limelight;

import com.limelightvision.FieldMap;
import edu.wpi.team190.gompeilib.io.camera.monocular.limelight.LimelightFieldMap;
import edu.wpi.team190.gompeilib.io.camera.monocular.limelight.LimelightModel;
import edu.wpi.team190.gompeilib.robot.subsystems.vision.VisionCoprocessorHardware;
import java.util.function.Supplier;
import org.wpilib.math.geometry.Pose3d;

/**
 * Builds a Limelight 4: one coprocessor running one camera under the same name. Configure it with
 * {@link VisionCoprocessorConfigLimelight#of}.
 */
public final class VisionCoprocessorHardwareLimelight4 {
  private VisionCoprocessorHardwareLimelight4() {}

  /**
   * Builds a real Limelight 4.
   *
   * @return the hardware
   */
  public static VisionCoprocessorHardware create() {
    return LimelightCoprocessorHardware.create(LimelightModel.LIMELIGHT_4);
  }

  /**
   * Builds a simulated Limelight 4, which sees the field's tags from the robot's true pose.
   *
   * @param fieldMap the tags on the field, e.g. from {@link LimelightFieldMap#fromField}
   * @param robotPose the robot's true pose, in WPILib's blue-origin field frame
   * @return the hardware
   */
  public static VisionCoprocessorHardware sim(FieldMap fieldMap, Supplier<Pose3d> robotPose) {
    return LimelightCoprocessorHardware.sim(LimelightModel.LIMELIGHT_4, fieldMap, robotPose);
  }

  /**
   * Builds a Limelight 4 for replaying logs it made: it reads nothing and applies no requests.
   *
   * @return the hardware
   */
  public static VisionCoprocessorHardware replay() {
    return LimelightCoprocessorHardware.replay(LimelightModel.LIMELIGHT_4);
  }
}
