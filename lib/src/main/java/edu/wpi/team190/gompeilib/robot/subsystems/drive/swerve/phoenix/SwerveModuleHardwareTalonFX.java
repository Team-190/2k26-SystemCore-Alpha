package edu.wpi.team190.gompeilib.robot.subsystems.drive.swerve.phoenix;

import edu.wpi.team190.gompeilib.io.encoder.phoenix.AbsoluteEncoderIOCANcoder;
import edu.wpi.team190.gompeilib.io.motor.phoenix.MotorIOTalonFX;
import edu.wpi.team190.gompeilib.robot.subsystems.drive.swerve.SwerveModuleConfig;
import edu.wpi.team190.gompeilib.robot.subsystems.drive.swerve.SwerveModuleHardware;

/** Builds a swerve module from TalonFX drive and turn motors and a CANcoder. */
public final class SwerveModuleHardwareTalonFX {
  private SwerveModuleHardwareTalonFX() {}

  /**
   * Builds a module's hardware.
   *
   * @param config the module's config
   * @return the hardware
   */
  public static SwerveModuleHardware create(SwerveModuleConfig config) {
    return new SwerveModuleHardware(
        MotorIOTalonFX.FACTORY,
        MotorIOTalonFX.FACTORY,
        new AbsoluteEncoderIOCANcoder(config.encoder()));
  }
}
