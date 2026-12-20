package edu.wpi.team190.gompeilib.robot.subsystems.vision;

import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RadiansPerSecond;

import edu.wpi.team190.gompeilib.logging.Trace;
import edu.wpi.team190.gompeilib.robot.subsystems.VirtualSubsystem;
import edu.wpi.team190.gompeilib.robot.subsystems.vision.data.VisionPoseObservation;
import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import java.util.function.Consumer;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

/**
 * Localizes the robot from its coprocessors' cameras. Each cycle every coprocessor is read once,
 * then every camera it runs is sent the robot's heading, read, and its poses filtered and weighed
 * (see {@link VisionPoseFilter}); the accepted measurements of all cameras go to one consumer, such
 * as a pose estimator. Each coprocessor logs under {@code Vision/Coprocessors/<name>} and each
 * camera under {@code Vision/Cameras/<name>}.
 */
public class Vision extends VirtualSubsystem {
  private final List<VisionCoprocessor> coprocessors;
  private final List<VisionCamera> cameras;
  private final List<VisionPoseFilter> filters = new ArrayList<>();
  private final Supplier<Field> field;
  private final Supplier<Rotation2d> heading;
  private final Supplier<ChassisVelocities> velocities;
  private final Consumer<List<VisionPoseObservation>> measurements;

  /**
   * Creates vision.
   *
   * @param config how poses are accepted and weighed
   * @param field the field, for bounds
   * @param heading the robot's field-relative heading
   * @param velocities the robot's robot-relative velocities
   * @param measurements receives each cycle's accepted measurements
   * @param coprocessors the coprocessors, and through them the cameras
   * @throws IllegalArgumentException if two coprocessors or two cameras share a name
   */
  public Vision(
      VisionConfig config,
      Supplier<Field> field,
      Supplier<Rotation2d> heading,
      Supplier<ChassisVelocities> velocities,
      Consumer<List<VisionPoseObservation>> measurements,
      VisionCoprocessor... coprocessors) {
    this.coprocessors = List.of(coprocessors);
    this.cameras =
        this.coprocessors.stream()
            .flatMap(coprocessor -> coprocessor.getCameras().stream())
            .toList();
    // Names are log topics, so two of either would log over each other
    Set<String> coprocessorNames = new HashSet<>();
    for (VisionCoprocessor coprocessor : this.coprocessors) {
      if (!coprocessorNames.add(coprocessor.getName())) {
        throw new IllegalArgumentException("Two coprocessors are named " + coprocessor.getName());
      }
    }
    Set<String> names = new HashSet<>();
    for (VisionCamera camera : this.cameras) {
      if (!names.add(camera.getName())) {
        throw new IllegalArgumentException("Two cameras are named " + camera.getName());
      }
    }
    this.field = field;
    this.heading = heading;
    this.velocities = velocities;
    this.measurements = measurements;
    for (VisionCamera camera : this.cameras) {
      filters.add(new VisionPoseFilter(config, camera.getConfig().stdDevs));
    }
  }

  @Override
  @Trace
  public void periodic() {
    Rotation2d robotHeading = heading.get();
    ChassisVelocities robotVelocities = velocities.get();
    Field currentField = field.get();

    for (VisionCoprocessor coprocessor : coprocessors) {
      coprocessor.periodic();
    }

    List<VisionPoseObservation> accepted = new ArrayList<>();
    for (int i = 0; i < cameras.size(); i++) {
      VisionCamera camera = cameras.get(i);
      String prefix = "Vision/Cameras/" + camera.getName();
      // Heading goes out before reading, for the camera's next heading-constrained solve
      camera
          .getCamera()
          .setRobotOrientation(
              Radians.of(robotHeading.getRadians()), RadiansPerSecond.of(robotVelocities.omega));
      camera.getCamera().periodic(prefix);

      List<VisionPoseObservation> fromCamera =
          filters
              .get(i)
              .filter(camera.getCamera().getObservations(), robotVelocities, currentField);
      Logger.recordOutput(
          prefix + "/AcceptedPoses",
          fromCamera.stream().map(VisionPoseObservation::pose).toArray(Pose2d[]::new));
      accepted.addAll(fromCamera);
    }

    Logger.recordOutput(
        "Vision/AcceptedPoses",
        accepted.stream().map(VisionPoseObservation::pose).toArray(Pose2d[]::new));
    measurements.accept(List.copyOf(accepted));
  }

  /**
   * Gets the coprocessors.
   *
   * @return the coprocessors
   */
  public List<VisionCoprocessor> getCoprocessors() {
    return coprocessors;
  }

  /**
   * Gets every coprocessor's cameras, in order.
   *
   * @return the cameras
   */
  public List<VisionCamera> getCameras() {
    return cameras;
  }
}
