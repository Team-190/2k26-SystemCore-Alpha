package edu.wpi.team190.gompeilib.math;

import org.wpilib.math.geometry.*;
import org.wpilib.math.shape.Rectangle2d;

public class GeometryUtil {
  /**
   * Creates a pure translating transform
   *
   * @param translation The translation to create the transform with
   * @return The resulting transform
   */
  public static Transform2d toTransform2d(Translation2d translation) {
    return new Transform2d(translation, new Rotation2d());
  }

  /**
   * Creates a pure translating transform
   *
   * @param x The x coordinate of the translation
   * @param y The y coordinate of the translation
   * @return The resulting transform
   */
  public static Transform2d toTransform2d(double x, double y) {
    return new Transform2d(x, y, new Rotation2d());
  }

  /**
   * Creates a pure rotating transform
   *
   * @param rotation The rotation to create the transform with
   * @return The resulting transform
   */
  public static Transform2d toTransform2d(Rotation2d rotation) {
    return new Transform2d(new Translation2d(), rotation);
  }

  /**
   * Converts a Pose2d to a Transform2d to be used in a kinematic chain
   *
   * @param pose The pose that will represent the transform
   * @return The resulting transform
   */
  public static Transform2d toTransform2d(Pose2d pose) {
    return new Transform2d(pose.getTranslation(), pose.getRotation());
  }

  /**
   * Checks if a pose is (0, 0, 0)
   *
   * @param pose The pose to check
   * @return Whether the pose is zero
   */
  public static boolean isZero(Pose2d pose) {
    return pose.getX() == 0.0 && pose.getY() == 0.0 && pose.getRotation().getDegrees() == 0.0;
  }

  /**
   * Checks if any poses are (0, 0, 0)
   *
   * @param poses The poses to check
   * @return Whether any poses are zero
   */
  public static boolean isZero(Pose2d[] poses) {
    for (Pose2d p : poses) {
      if (isZero(p)) {
        return true;
      }
    }
    return false;
  }

  /**
   * Checks if a translation is (0, 0)
   *
   * @param translation The translation to check
   * @return Whether the translation is zero
   */
  public static boolean isZero(Translation2d translation) {
    return translation.getX() == 0.0 && translation.getY() == 0.0;
  }

  /**
   * Checks if a rotation is zero
   *
   * @param rotation The rotation to check
   * @return Whether the rotation is zero
   */
  public static boolean isZero(Rotation2d rotation) {
    return rotation.getDegrees() == 0.0;
  }

  /**
   * Checks if a pose is NaN
   *
   * @param pose The pose to check
   * @return Whether the pose is NaN
   */
  public static boolean isNaN(Pose2d pose) {
    return Double.isNaN(pose.getX())
        || Double.isNaN(pose.getY())
        || Double.isNaN(pose.getRotation().getDegrees());
  }

  /**
   * Checks if any poses are NaN
   *
   * @param poses The poses to check
   * @return Whether any poses are NaN
   */
  public static boolean isNaN(Pose2d[] poses) {
    for (Pose2d p : poses) {
      if (isNaN(p)) {
        return true;
      }
    }
    return false;
  }

  /**
   * @param rectangle2ds Array of rectangles to check if the pose is in
   * @param pose The pose to check is contained by the rectangle
   * @return Whether the pose is contained by the rectangle
   */
  public static boolean contains(Rectangle2d[] rectangle2ds, Pose2d pose) {
    for (Rectangle2d rectangle : rectangle2ds) {
      if (rectangle.contains(pose.getTranslation())) {
        return true;
      }
    }
    return false;
  }

  /**
   * @param rectangle2ds Array of rectangles to check against
   * @param pose Center of the target rectangle
   * @param x Full width of the target rectangle
   * @param y Full height of the target rectangle
   * @return Whether ANY part of the target rectangle is inside any rectangle
   */
  public static boolean intersects(Rectangle2d[] rectangle2ds, Pose2d pose, double x, double y) {
    Rectangle2d target = new Rectangle2d(pose, x, y);
    for (Rectangle2d rectangle : rectangle2ds) {
      if (!separated(rectangle, target) && !separated(target, rectangle)) {
        return true;
      }
    }
    return false;
  }

  /**
   * Checks whether the robot's footprint at either pose, or the straight path between the two
   * poses, touches any rectangle. Catches fast motion that would skip over a zone between loops.
   *
   * @param rectangle2ds the rectangles to check against
   * @param robotPose the current robot pose
   * @param lookaheadPose the predicted future robot pose
   * @param bumperWidth the full width of the robot footprint
   * @param bumperLength the full length of the robot footprint
   * @return whether the robot touches any rectangle now, at the lookahead, or in between
   */
  public static boolean intersects(
      Rectangle2d[] rectangle2ds,
      Pose2d robotPose,
      Pose2d lookaheadPose,
      double bumperWidth,
      double bumperLength) {
    if (intersects(rectangle2ds, robotPose, bumperWidth, bumperLength)
        || intersects(rectangle2ds, lookaheadPose, bumperWidth, bumperLength)) {
      return true;
    }

    Translation2d pathStart = robotPose.getTranslation();
    Translation2d pathVector = lookaheadPose.getTranslation().minus(pathStart);

    for (Rectangle2d zone : rectangle2ds) {
      Pose2d[] zonePoses = rectanglePose2ds(zone);
      for (int cornerIndex = 0; cornerIndex < 4; cornerIndex++) {
        Translation2d wallStart = zonePoses[cornerIndex].getTranslation();
        Translation2d wallEnd = zonePoses[(cornerIndex + 1) % 4].getTranslation();
        Translation2d wallVector = wallEnd.minus(wallStart);

        double crossOfDirections =
            pathVector.getX() * wallVector.getY() - pathVector.getY() * wallVector.getX();
        if (crossOfDirections == 0) {
          continue; // The path is parallel to this wall, so it can't cross it
        }

        Translation2d pathStartToWallStart = wallStart.minus(pathStart);

        // 0 = at the robot, 1 = at the lookahead
        double fractionAlongPath =
            (pathStartToWallStart.getX() * wallVector.getY()
                    - pathStartToWallStart.getY() * wallVector.getX())
                / crossOfDirections;

        // 0 = at wallStart, 1 = at wallEnd
        double fractionAlongWall =
            (pathStartToWallStart.getX() * pathVector.getY()
                    - pathStartToWallStart.getY() * pathVector.getX())
                / crossOfDirections;

        if (fractionAlongPath >= 0
            && fractionAlongPath <= 1
            && fractionAlongWall >= 0
            && fractionAlongWall <= 1) {
          return true;
        }
      }
    }
    return false;
  }

  /**
   * Whether a line along one of the first rectangle's sides has the second rectangle entirely on
   * its far side. Two rectangles are apart exactly when this is true for either one.
   */
  private static boolean separated(Rectangle2d first, Rectangle2d second) {
    Transform2d offset = second.getCenter().minus(first.getCenter());
    double cos = Math.abs(offset.getRotation().getCos());
    double sin = Math.abs(offset.getRotation().getSin());
    // How far the second rectangle reaches from its own center along the first one's axes
    double xReach = (second.getXWidth() * cos + second.getYWidth() * sin) / 2.0;
    double yReach = (second.getXWidth() * sin + second.getYWidth() * cos) / 2.0;
    return Math.abs(offset.getX()) > first.getXWidth() / 2.0 + xReach
        || Math.abs(offset.getY()) > first.getYWidth() / 2.0 + yReach;
  }

  /**
   * @param rectangle2ds Array of rectangles to check if the translation is in
   * @param translation2d The translation to check is contained by the rectangle
   * @return Whether the translation is contained by the rectangle
   */
  public static boolean contains(Rectangle2d[] rectangle2ds, Translation2d translation2d) {
    for (Rectangle2d rectangle : rectangle2ds) {
      if (rectangle.contains(translation2d)) {
        return true;
      }
    }
    return false;
  }

  /**
   * Gets the center and corners of a rectangle2d
   *
   * @param rectangle2d The rectangle2d to get the center and corners of
   * @return The poses from the rectangle2d
   */
  public static Pose2d[] rectanglePose2ds(Rectangle2d rectangle2d) {
    Pose2d center = rectangle2d.getCenter();
    double x = rectangle2d.getXWidth() / 2.0;
    double y = rectangle2d.getYWidth() / 2.0;
    return new Pose2d[] {
      center.transformBy(toTransform2d(x, y)),
      center.transformBy(toTransform2d(-x, y)),
      center.transformBy(toTransform2d(-x, -y)),
      center.transformBy(toTransform2d(x, -y)),
      center
    };
  }
}
