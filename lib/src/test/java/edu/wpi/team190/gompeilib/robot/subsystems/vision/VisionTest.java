package edu.wpi.team190.gompeilib.robot.subsystems.vision;

import static org.junit.jupiter.api.Assertions.*;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RadiansPerSecond;

import edu.wpi.team190.gompeilib.GompeiLibTestBase;
import edu.wpi.team190.gompeilib.io.camera.coprocessor.interfaces.CoprocessorIO;
import edu.wpi.team190.gompeilib.io.camera.monocular.config.CameraMount;
import edu.wpi.team190.gompeilib.io.camera.monocular.config.CameraPipeline;
import edu.wpi.team190.gompeilib.io.camera.monocular.config.MonocularCameraConfig;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.DetectionObservation;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.FiducialObservation;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.FrameObservation;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.MonocularCameraObservations;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.PipelineType;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.PoseObservation;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.PoseSolver;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.TargetCorners;
import edu.wpi.team190.gompeilib.io.camera.monocular.interfaces.FrameDecoder;
import edu.wpi.team190.gompeilib.io.camera.monocular.interfaces.MonocularCameraIO;
import edu.wpi.team190.gompeilib.io.camera.monocular.outputs.MonocularCameraRequest;
import edu.wpi.team190.gompeilib.robot.subsystems.vision.data.VisionPoseObservation;
import edu.wpi.team190.gompeilib.robot.subsystems.vision.limelight.VisionCoprocessorConfigLimelight;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;

public class VisionTest extends GompeiLibTestBase {
  private static final Pose3d ROBOT = new Pose3d(5, 4, 0, Rotation3d.ZERO);

  /** A camera that sees two tags in one frame each cycle, solved both ways */
  private static class TwoTagIO implements MonocularCameraIO {
    final List<double[]> orientations = new ArrayList<>();
    long frame = 0;

    @Override
    public void setControl(MonocularCameraRequest request) {}

    @Override
    public boolean isConnected() {
      return true;
    }

    @Override
    public void setRobotOrientation(Angle yaw, AngularVelocity yawRate) {
      orientations.add(new double[] {yaw.in(Radians), yawRate.in(RadiansPerSecond)});
    }

    @Override
    public FrameDecoder decoder() {
      return (status, robotToCamera, pipelines) -> {
        frame++;
        double timestamp = frame;
        FiducialObservation[] tags = new FiducialObservation[2];
        for (int i = 0; i < 2; i++) {
          tags[i] =
              new FiducialObservation(
                  frame,
                  timestamp,
                  7 + i,
                  0,
                  0,
                  1,
                  0.1,
                  Transform3d.ZERO,
                  Transform3d.ZERO,
                  2,
                  TargetCorners.NONE,
                  0,
                  0);
        }
        return new MonocularCameraObservations(
            new FrameObservation[] {
              new FrameObservation(
                  frame, timestamp, 0.02, 0, PipelineType.FIDUCIAL, false, robotToCamera)
            },
            tags,
            new PoseObservation[] {
              pose(frame, timestamp, PoseSolver.MULTI_TAG),
              pose(frame, timestamp, PoseSolver.MULTI_TAG_HEADING_CONSTRAINED)
            },
            new DetectionObservation[0],
            new String[0]);
      };
    }

    private static PoseObservation pose(long frame, double timestamp, PoseSolver solver) {
      return new PoseObservation(frame, timestamp, solver, ROBOT, 2, 2.0, 1, 0, 0, 0, 0, 0, 0);
    }
  }

  /** A standalone Limelight-style coprocessor running one camera */
  static VisionCoprocessor coprocessor(VisionCameraConfig camera, MonocularCameraIO io) {
    return new VisionCoprocessor(
        VisionCoprocessorConfigLimelight.of(camera),
        new VisionCoprocessorHardware(CoprocessorIO.REPLAY_FACTORY, c -> io));
  }

  static VisionCameraConfig config(String name) {
    return VisionCameraConfig.builder()
        .withCamera(
            MonocularCameraConfig.builder()
                .withName(name)
                .withMount(new CameraMount.Fixed(Pose3d.ZERO))
                .withPipelines(List.of(new CameraPipeline.Stored("tags", 0, PipelineType.FIDUCIAL)))
                .build())
        .withStdDevs(new VisionStdDevs(0.05, 10.0, 0.02))
        .build();
  }

  @Test
  public void testEveryCameraIsOrientedReadAndFilteredIntoOneConsumer() {
    TwoTagIO left = new TwoTagIO();
    TwoTagIO right = new TwoTagIO();
    List<List<VisionPoseObservation>> received = new ArrayList<>();
    Vision vision =
        new Vision(
            VisionConfig.DEFAULT,
            () -> null,
            () -> Rotation2d.fromDegrees(90),
            () -> new ChassisVelocities(0, 0, 0.01),
            received::add,
            coprocessor(config("left"), left),
            coprocessor(config("right"), right));

    vision.periodic();

    assertEquals(Math.PI / 2, left.orientations.get(0)[0], 1e-9);
    assertEquals(0.01, left.orientations.get(0)[1], 1e-9);
    assertEquals(1, right.orientations.size());
    assertEquals(1, received.size(), "one batch per cycle");
    // Each camera: heading-constrained XY, then multi-tag heading while nearly still
    assertEquals(4, received.get(0).size());
    assertEquals(ROBOT.toPose2d(), received.get(0).get(0).pose());
    assertEquals(Double.POSITIVE_INFINITY, received.get(0).get(0).stddevs().get(2, 0));
    assertEquals(Double.POSITIVE_INFINITY, received.get(0).get(1).stddevs().get(0, 0));
    assertEquals(
        List.of("left", "right"), vision.getCameras().stream().map(VisionCamera::getName).toList());
    assertEquals(
        List.of("left", "right"),
        vision.getCoprocessors().stream().map(VisionCoprocessor::getName).toList());
  }

  @Test
  public void testCamerasAreFilteredIndependently() {
    // Both cameras report the same timestamps; neither drops the other's frames as repeats
    TwoTagIO left = new TwoTagIO();
    TwoTagIO right = new TwoTagIO();
    List<VisionPoseObservation> received = new ArrayList<>();
    Vision vision =
        new Vision(
            VisionConfig.DEFAULT,
            () -> null,
            () -> Rotation2d.ZERO,
            () -> new ChassisVelocities(0, 0, 0),
            received::addAll,
            coprocessor(config("left"), left),
            coprocessor(config("right"), right));
    vision.periodic();
    vision.periodic();
    assertEquals(8, received.size());
  }
}
