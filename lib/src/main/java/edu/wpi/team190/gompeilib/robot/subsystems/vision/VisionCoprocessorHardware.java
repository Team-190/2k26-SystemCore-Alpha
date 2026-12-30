package edu.wpi.team190.gompeilib.robot.subsystems.vision;

import edu.wpi.team190.gompeilib.io.camera.coprocessor.interfaces.CoprocessorIOFactory;
import edu.wpi.team190.gompeilib.io.camera.monocular.interfaces.MonocularCameraIOFactory;
import java.util.Objects;

/**
 * The components one vision coprocessor is built from. There is no vendor-neutral replay hardware:
 * replaying a camera needs the capabilities of the device that made the log, so each vendor's
 * builder offers its own, such as {@code VisionCoprocessorHardwareLimelight4.replay()}.
 *
 * @param coprocessor how to build the coprocessor
 * @param cameras how to build each camera it runs
 */
public record VisionCoprocessorHardware(
    CoprocessorIOFactory coprocessor, MonocularCameraIOFactory cameras) {
  public VisionCoprocessorHardware {
    Objects.requireNonNull(coprocessor, "coprocessor");
    Objects.requireNonNull(cameras, "cameras");
  }
}
