package edu.wpi.team190.gompeilib.io.camera.monocular.config;

import static org.wpilib.units.Units.RadiansPerSecond;

import java.util.Objects;
import java.util.function.Supplier;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;

/**
 * Where a camera sits on the robot. A camera on a mechanism is told one fixed nominal pose, which
 * is never changed while it runs, so frames never race a pose update. Each frame is then corrected
 * for where the mechanism actually held the camera when it captured that frame.
 */
public sealed interface CameraMount {
  /**
   * Gets the pose the camera device is told it sits at, which every frame is solved against.
   *
   * @return the nominal pose in robot space
   */
  Pose3d nominal();

  /**
   * Gets where the camera sits now.
   *
   * @return the camera's pose in robot space
   */
  Pose3d current();

  /**
   * Gets how fast the mechanism is turning the camera about the robot's vertical axis.
   *
   * @return the camera's yaw rate relative to the robot
   */
  AngularVelocity yawVelocity();

  /**
   * A camera bolted to the robot.
   *
   * @param robotToCamera the camera's pose in robot space
   */
  record Fixed(Pose3d robotToCamera) implements CameraMount {
    public Fixed {
      Objects.requireNonNull(robotToCamera, "robotToCamera");
    }

    @Override
    public Pose3d nominal() {
      return robotToCamera;
    }

    @Override
    public Pose3d current() {
      return robotToCamera;
    }

    @Override
    public AngularVelocity yawVelocity() {
      return RadiansPerSecond.of(0.0);
    }
  }

  /**
   * A camera on a mechanism, such as a turret, elevator or pivot.
   *
   * @param nominalRobotToCamera the pose the camera device is told, usually the mechanism at zero
   * @param robotToCamera where the mechanism holds the camera now, in robot space
   * @param yawRate how fast the mechanism turns the camera about the robot's vertical axis
   */
  record Moving(
      Pose3d nominalRobotToCamera,
      Supplier<Pose3d> robotToCamera,
      Supplier<AngularVelocity> yawRate)
      implements CameraMount {
    public Moving {
      Objects.requireNonNull(nominalRobotToCamera, "nominalRobotToCamera");
      Objects.requireNonNull(robotToCamera, "robotToCamera");
      Objects.requireNonNull(yawRate, "yawRate");
    }

    /**
     * Creates a camera on a mechanism that doesn't turn it, such as an elevator.
     *
     * @param nominalRobotToCamera the pose the camera device is told
     * @param robotToCamera where the mechanism holds the camera now
     */
    public Moving(Pose3d nominalRobotToCamera, Supplier<Pose3d> robotToCamera) {
      this(nominalRobotToCamera, robotToCamera, () -> RadiansPerSecond.of(0.0));
    }

    @Override
    public Pose3d nominal() {
      return nominalRobotToCamera;
    }

    @Override
    public Pose3d current() {
      return robotToCamera.get();
    }

    @Override
    public AngularVelocity yawVelocity() {
      return yawRate.get();
    }
  }

  /**
   * Creates a camera on a turret. The camera is told the pose it has with the turret at zero.
   *
   * @param robotToRotationAxis the turret's rotation axis in robot space; the turret turns about
   *     this frame's Z axis
   * @param rotationAxisToLens the lens relative to the rotation axis, with the turret at zero
   * @param angle the turret's angle now
   * @param velocity the turret's angular velocity now
   * @return the mount
   */
  static Moving turret(
      Transform3d robotToRotationAxis,
      Transform3d rotationAxisToLens,
      Supplier<Angle> angle,
      Supplier<AngularVelocity> velocity) {
    Objects.requireNonNull(angle, "angle");
    return new Moving(
        turretPose(robotToRotationAxis, rotationAxisToLens, Rotation3d.ZERO),
        () ->
            turretPose(
                robotToRotationAxis,
                rotationAxisToLens,
                new Rotation3d(0, 0, angle.get().baseUnitMagnitude())),
        velocity);
  }

  private static Pose3d turretPose(
      Transform3d robotToRotationAxis, Transform3d rotationAxisToLens, Rotation3d turn) {
    return Pose3d.ZERO
        .transformBy(robotToRotationAxis)
        .transformBy(new Transform3d(Translation3d.ZERO, turn))
        .transformBy(rotationAxisToLens);
  }
}
