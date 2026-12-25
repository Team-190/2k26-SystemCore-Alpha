package edu.wpi.team190.gompeilib.io.camera.monocular.limelight;

import static org.junit.jupiter.api.Assertions.*;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.RadiansPerSecond;

import com.limelightvision.FieldMap;
import com.limelightvision.Limelight;
import com.limelightvision.sim.LimelightHardware;
import edu.wpi.team190.gompeilib.GompeiLibTestBase;
import edu.wpi.team190.gompeilib.io.camera.monocular.MonocularCamera;
import edu.wpi.team190.gompeilib.io.camera.monocular.config.CameraMount;
import edu.wpi.team190.gompeilib.io.camera.monocular.config.CameraPipeline;
import edu.wpi.team190.gompeilib.io.camera.monocular.config.MonocularCameraConfig;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.FiducialObservation;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.MonocularCameraObservations;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.PipelineType;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.PoseObservation;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.PoseSolver;
import edu.wpi.team190.gompeilib.io.camera.monocular.interfaces.MonocularCameraIO;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;

public class MonocularCameraIOLimelightSimTest extends GompeiLibTestBase {
  private static final double FIELD_LENGTH = 16.0;
  private static final double FIELD_WIDTH = 8.0;

  /** One tag at field center, 0.5 m up, facing the blue wall */
  private static final String FIELD_MAP =
      "{\"fieldlength\":16.0,\"fieldwidth\":8.0,\"fiducials\":[{\"id\":1,\"size\":165.1,"
          + "\"family\":\"apriltag3_36h11_classic\","
          + "\"transform\":[-1,0,0,0, 0,-1,0,0, 0,0,1,0.5, 0,0,0,1]}]}";

  private static final List<CameraPipeline> PIPELINES =
      List.of(new CameraPipeline.Stored("tags", 0, PipelineType.FIDUCIAL));

  /** Builds a camera on a simulated Limelight and runs one cycle with the robot at a pose */
  private static MonocularCameraObservations observe(
      String name, CameraMount mount, Pose3d robotPose) {
    return observe(
        name, LimelightModel.LIMELIGHT_4, LimelightHardware.LIMELIGHT_4, mount, robotPose);
  }

  private static MonocularCameraObservations observe(
      String name,
      LimelightModel model,
      LimelightHardware hardware,
      CameraMount mount,
      Pose3d robotPose) {
    MonocularCameraConfig config =
        MonocularCameraConfig.builder()
            .withName(name)
            .withMount(mount)
            .withPipelines(PIPELINES)
            .build();
    MonocularCamera camera =
        new MonocularCamera(
            config,
            c -> {
              MonocularCameraIOLimelightSim sim =
                  new MonocularCameraIOLimelightSim(
                      c, model, hardware, FieldMap.fromString(FIELD_MAP), () -> robotPose);
              sim.getSim().withSeed(190).withPixelNoise(0);
              return sim;
            });
    camera.periodic("Vision/" + name);
    return camera.getObservations();
  }

  private static PoseObservation singleCameraSolve(MonocularCameraObservations observations) {
    return List.of(observations.poses()).stream()
        .filter(p -> p.solver() != PoseSolver.MULTI_TAG_HEADING_CONSTRAINED)
        .findFirst()
        .orElseThrow();
  }

  @Test
  public void testSimulatedTagIsObservedThroughTheRealIO() {
    // The robot sits 3 m from the tag, facing it
    Pose3d robotPose = new Pose3d(FIELD_LENGTH / 2 - 3, FIELD_WIDTH / 2, 0, Rotation3d.ZERO);
    MonocularCameraObservations observations =
        observe(
            "limelight-simtest",
            new CameraMount.Fixed(new Pose3d(0, 0, 0.5, Rotation3d.ZERO)),
            robotPose);

    assertEquals(1, observations.frames().length, "frames");
    assertEquals(1, observations.fiducials().length, "fiducials");
    FiducialObservation tag = observations.fiducials()[0];
    assertEquals(1, tag.tagId());
    assertEquals(3.0, tag.distanceMeters(), 0.05);
    // Not checked: the direction of cameraToTag. LimelightLib's simulator publishes camera-space
    // poses in WPILib axes, while Limelight documents hardware as X right, Y down, Z out of the
    // lens, which LimelightConversions follows. Only hardware can say which the 2027 firmware
    // sends.
    assertEquals(3.0, tag.cameraToTag().getTranslation().getNorm(), 0.05);

    PoseObservation pose = singleCameraSolve(observations);
    assertEquals(robotPose.getX(), pose.robotPose().getX(), 0.05);
    assertEquals(robotPose.getY(), pose.robotPose().getY(), 0.05);
  }

  @Test
  public void testTurretCameraResolvesToTheTrueRobotPose() {
    // The turret holds the camera 90° left; the robot faces -90° so the camera faces the tag
    CameraMount mount =
        CameraMount.turret(
            Transform3d.ZERO,
            new Transform3d(new Translation3d(0.2, 0, 0.5), Rotation3d.ZERO),
            () -> Degrees.of(90),
            () -> RadiansPerSecond.of(0));
    Pose3d robotPose =
        new Pose3d(FIELD_LENGTH / 2 - 3, FIELD_WIDTH / 2, 0, new Rotation3d(0, 0, -Math.PI / 2));
    MonocularCameraObservations observations = observe("limelight-simturret", mount, robotPose);

    assertEquals(1, observations.fiducials().length, "fiducials");
    // The lens sits 0.2 m closer to the tag than the turret axis
    assertEquals(2.8, observations.fiducials()[0].distanceMeters(), 0.05);
    PoseObservation pose = singleCameraSolve(observations);
    assertEquals(robotPose.getX(), pose.robotPose().getX(), 0.05);
    assertEquals(robotPose.getY(), pose.robotPose().getY(), 0.05);
    assertEquals(-Math.PI / 2, pose.robotPose().getRotation().toRotation2d().getRadians(), 0.02);
  }

  @Test
  public void testSystemCoreUsbCameraIsObservedThroughTheRealIO() {
    Pose3d robotPose = new Pose3d(FIELD_LENGTH / 2 - 3, FIELD_WIDTH / 2, 0, Rotation3d.ZERO);
    MonocularCameraObservations observations =
        observe(
            Limelight.SYSTEMCORE_USB0,
            LimelightModel.SYSTEMCORE_USB,
            LimelightHardware.ARDUCAM_OV9281_USB,
            new CameraMount.Fixed(new Pose3d(0, 0, 0.5, Rotation3d.ZERO)),
            robotPose);

    assertEquals(1, observations.fiducials().length, "fiducials");
    assertEquals(3.0, observations.fiducials()[0].distanceMeters(), 0.05);
  }

  @Test
  public void testSystemCoreUsbCameraNeedsItsHardwareNamed() {
    MonocularCameraConfig config =
        MonocularCameraConfig.builder()
            .withName(Limelight.SYSTEMCORE_USB1)
            .withMount(new CameraMount.Fixed(Pose3d.ZERO))
            .withPipelines(PIPELINES)
            .build();
    FieldMap fieldMap = FieldMap.fromString(FIELD_MAP);
    assertThrows(
        IllegalArgumentException.class,
        () ->
            new MonocularCameraIOLimelightSim(
                config, LimelightModel.SYSTEMCORE_USB, fieldMap, Pose3d::new));
    // A Limelight 4 has an IMU; this USB camera doesn't
    assertThrows(
        IllegalArgumentException.class,
        () ->
            new MonocularCameraIOLimelightSim(
                config,
                LimelightModel.SYSTEMCORE_USB,
                LimelightHardware.LIMELIGHT_4,
                fieldMap,
                Pose3d::new));
  }

  @Test
  public void testLimelightSimUsesTheModelsOwnHardware() {
    MonocularCameraConfig config =
        MonocularCameraConfig.builder()
            .withName("limelight-default")
            .withMount(new CameraMount.Fixed(Pose3d.ZERO))
            .withPipelines(PIPELINES)
            .build();
    MonocularCameraIOLimelightSim sim =
        new MonocularCameraIOLimelightSim(
            config, LimelightModel.LIMELIGHT_4, FieldMap.fromString(FIELD_MAP), Pose3d::new);
    assertTrue(sim.capabilities().internalIMU());
    assertNotNull(sim.getSim());
  }

  @Test
  public void testLimelightWithAnIMUNeedsHardwareWithOne() {
    MonocularCameraConfig config =
        MonocularCameraConfig.builder()
            .withName("limelight-mismatch")
            .withMount(new CameraMount.Fixed(Pose3d.ZERO))
            .withPipelines(PIPELINES)
            .build();
    IllegalArgumentException error =
        assertThrows(
            IllegalArgumentException.class,
            () ->
                new MonocularCameraIOLimelightSim(
                    config,
                    LimelightModel.LIMELIGHT_4,
                    LimelightHardware.ARDUCAM_OV9281_USB,
                    FieldMap.fromString(FIELD_MAP),
                    Pose3d::new));
    assertTrue(error.getMessage().contains("has no IMU"), error.getMessage());
  }

  @Test
  public void testDeployedPipelineRunsOnTheSim() {
    Pose3d robotPose = new Pose3d(FIELD_LENGTH / 2 - 3, FIELD_WIDTH / 2, 0, Rotation3d.ZERO);
    MonocularCameraConfig config =
        MonocularCameraConfig.builder()
            .withName("limelight-deployed")
            .withMount(new CameraMount.Fixed(new Pose3d(0, 0, 0.5, Rotation3d.ZERO)))
            .withPipelines(
                List.of(
                    LimelightPipelines.fromContents(
                        "tags", 0, "tags.vpr", "{\"pipeline_type\":\"pipe_fiducial\"}")))
            .build();
    MonocularCamera camera =
        new MonocularCamera(
            config,
            c -> {
              MonocularCameraIOLimelightSim sim =
                  new MonocularCameraIOLimelightSim(
                      c,
                      LimelightModel.LIMELIGHT_4,
                      FieldMap.fromString(FIELD_MAP),
                      () -> robotPose);
              sim.getSim().withSeed(190).withPixelNoise(0);
              return sim;
            });
    camera.periodic("Vision/limelight-deployed");

    MonocularCameraObservations observations = camera.getObservations();
    assertEquals(1, observations.frames().length);
    assertTrue(observations.frames()[0].pipelineOverrideActive());
    assertEquals(1, observations.fiducials()[0].tagId());
  }

  @Test
  public void testFactoriesBuildSimulatedLimelights() {
    MonocularCameraConfig config =
        MonocularCameraConfig.builder()
            .withName("limelight-factory")
            .withMount(new CameraMount.Fixed(Pose3d.ZERO))
            .withPipelines(PIPELINES)
            .build();
    FieldMap fieldMap = FieldMap.fromString(FIELD_MAP);

    MonocularCameraIO limelight4 =
        MonocularCameraIOLimelightSim.factory(LimelightModel.LIMELIGHT_4, fieldMap, Pose3d::new)
            .create(config);
    assertInstanceOf(MonocularCameraIOLimelightSim.class, limelight4);
    assertTrue(limelight4.capabilities().internalIMU());

    MonocularCameraIO usb =
        MonocularCameraIOLimelightSim.factory(
                LimelightModel.SYSTEMCORE_USB,
                LimelightHardware.ARDUCAM_OV9281_USB,
                fieldMap,
                Pose3d::new)
            .create(config.toBuilder().withName(Limelight.SYSTEMCORE_USB2).build());
    assertInstanceOf(MonocularCameraIOLimelightSim.class, usb);
    assertFalse(usb.capabilities().internalIMU());
  }
}
