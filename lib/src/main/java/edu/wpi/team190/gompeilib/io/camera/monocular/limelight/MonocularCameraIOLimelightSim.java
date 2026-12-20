package edu.wpi.team190.gompeilib.io.camera.monocular.limelight;

import com.limelightvision.FieldMap;
import com.limelightvision.PipelineConfiguration;
import com.limelightvision.sim.LimelightHardware;
import com.limelightvision.sim.LimelightSim;
import edu.wpi.team190.gompeilib.io.camera.monocular.config.CameraMount;
import edu.wpi.team190.gompeilib.io.camera.monocular.config.CameraPipeline;
import edu.wpi.team190.gompeilib.io.camera.monocular.config.MonocularCameraConfig;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.MonocularCameraTelemetry;
import edu.wpi.team190.gompeilib.io.camera.monocular.interfaces.MonocularCameraIOFactory;
import edu.wpi.team190.gompeilib.logging.Trace;
import java.util.function.Supplier;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Transform3d;

/**
 * A Limelight running in Limelight's own simulator, which publishes frames over NetworkTables the
 * way the real device does, so the real camera IO reads it unchanged. Deployed pipelines are loaded
 * into their slots; stored pipelines run the simulator's default, an AprilTag pipeline. The
 * simulator models fiducial pipelines only, so detection pipelines produce no detections.
 */
public class MonocularCameraIOLimelightSim extends MonocularCameraIOLimelight {
  /**
   * Builds simulated Limelights of one model on its own hardware.
   *
   * @param model the Limelight to simulate; not {@link LimelightModel#SYSTEMCORE_USB}, whose
   *     hardware depends on the camera plugged in
   * @param fieldMap the tags on the field
   * @param robotPose the robot's true pose, in WPILib's blue-origin field frame
   * @return the factory
   */
  public static MonocularCameraIOFactory factory(
      LimelightModel model, FieldMap fieldMap, Supplier<Pose3d> robotPose) {
    return config -> new MonocularCameraIOLimelightSim(config, model, fieldMap, robotPose);
  }

  /**
   * Builds simulated Limelights of one model on the given camera hardware.
   *
   * @param model the Limelight to simulate
   * @param hardware the camera hardware, e.g. {@link LimelightHardware#ARDUCAM_OV9281_USB} for a
   *     USB camera on SystemCore
   * @param fieldMap the tags on the field
   * @param robotPose the robot's true pose, in WPILib's blue-origin field frame
   * @return the factory
   */
  public static MonocularCameraIOFactory factory(
      LimelightModel model,
      LimelightHardware hardware,
      FieldMap fieldMap,
      Supplier<Pose3d> robotPose) {
    return config ->
        new MonocularCameraIOLimelightSim(config, model, hardware, fieldMap, robotPose);
  }

  private final LimelightSim sim;
  private final CameraMount mount;
  private final Supplier<Pose3d> robotPose;

  /**
   * Creates a simulated Limelight of a model that decides its own hardware, such as a Limelight 4.
   *
   * @param config the camera's config
   * @param model the Limelight to simulate
   * @param fieldMap the tags on the field
   * @param robotPose the robot's true pose, in WPILib's blue-origin field frame
   * @throws IllegalArgumentException for a SystemCore USB camera, whose hardware depends on the
   *     camera plugged in
   */
  public MonocularCameraIOLimelightSim(
      MonocularCameraConfig config,
      LimelightModel model,
      FieldMap fieldMap,
      Supplier<Pose3d> robotPose) {
    this(
        config,
        model,
        model
            .defaultSimHardware()
            .orElseThrow(
                () ->
                    new IllegalArgumentException(
                        model + " has no default hardware; pass the USB camera's preset")),
        fieldMap,
        robotPose);
  }

  /**
   * Creates a simulated Limelight on the given camera hardware.
   *
   * @param config the camera's config
   * @param model the Limelight to simulate
   * @param hardware the camera hardware, e.g. {@link LimelightHardware#ARDUCAM_OV9281_USB} for a
   *     USB camera on SystemCore
   * @param fieldMap the tags on the field
   * @param robotPose the robot's true pose, in WPILib's blue-origin field frame
   * @throws IllegalArgumentException if the hardware's IMU disagrees with the model's
   */
  @SuppressWarnings("resource")
  public MonocularCameraIOLimelightSim(
      MonocularCameraConfig config,
      LimelightModel model,
      LimelightHardware hardware,
      FieldMap fieldMap,
      Supplier<Pose3d> robotPose) {
    super(config, model);
    if (hardware.hasIMU() != model.hasInternalIMU()) {
      throw new IllegalArgumentException(
          hardware.getLabel() + (hardware.hasIMU() ? " has" : " has no") + " IMU, unlike " + model);
    }
    this.mount = config.mount;
    this.robotPose = robotPose;
    this.sim =
        new LimelightSim(limelight, hardware)
            .withFieldMap(fieldMap)
            .withCameraPose(mount.nominal());
    for (CameraPipeline pipeline : config.pipelines) {
      if (pipeline instanceof CameraPipeline.Deployed deployed) {
        sim.withPipeline(deployed.index(), PipelineConfiguration.fromString(deployed.contents()));
      }
    }
  }

  /**
   * Gets the underlying simulator, for noise, latency and disconnect settings.
   *
   * @return the simulator
   */
  public LimelightSim getSim() {
    return sim;
  }

  /**
   * Advances the simulation, then reads it. Limelight's simulator places the camera at the pose the
   * camera IO told it, the mount's nominal pose, so it is handed the robot pose that puts that
   * nominal camera where the real camera is.
   */
  @Override
  @Trace
  public void updateInputs(MonocularCameraTelemetry telemetry) {
    sim.update(
        robotPose
            .get()
            .transformBy(new Transform3d(Pose3d.ZERO, mount.current()))
            .transformBy(new Transform3d(Pose3d.ZERO, mount.nominal()).inverse()));
    super.updateInputs(telemetry);
  }
}
