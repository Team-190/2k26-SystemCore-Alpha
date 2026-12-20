package edu.wpi.team190.gompeilib.robot.subsystems.vision;

/**
 * How much {@link Vision} trusts one camera's poses: coefficients scaled by average tag distance
 * and tag count into standard deviations. A large heading coefficient leaves heading to the gyro.
 *
 * @param multiTagXY X and Y, for poses solved from the tags alone, such as Limelight MegaTag1
 * @param multiTagTheta heading, for poses solved from the tags alone
 * @param headingConstrainedXY X and Y, for poses solved with the robot's heading fixed, such as
 *     Limelight MegaTag2
 */
public record VisionStdDevs(double multiTagXY, double multiTagTheta, double headingConstrainedXY) {}
