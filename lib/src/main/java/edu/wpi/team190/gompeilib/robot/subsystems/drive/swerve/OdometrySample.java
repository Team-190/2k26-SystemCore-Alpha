package edu.wpi.team190.gompeilib.robot.subsystems.drive.swerve;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModulePosition;

/**
 * The drive's heading and module positions, sampled at one moment.
 *
 * @param timestamp when the sample was taken, in seconds, on the same clock as {@link
 *     org.wpilib.system.Timer#getMonotonicTimestamp()}
 * @param heading the raw gyro heading, or the heading from the wheels if the gyro is disconnected
 * @param modulePositions the module positions: front left, front right, back left, back right
 */
public record OdometrySample(
    double timestamp, Rotation2d heading, SwerveModulePosition[] modulePositions) {}
