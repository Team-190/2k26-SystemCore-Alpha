package edu.wpi.team190.gompeilib.io.camera.monocular.limelight;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.Mockito.*;
import static org.wpilib.units.Units.Millimeters;

import com.limelightvision.FieldMap;
import com.limelightvision.Limelight;
import com.limelightvision.sim.LimelightHardware;
import edu.wpi.team190.gompeilib.GompeiLibTestBase;
import edu.wpi.team190.gompeilib.io.camera.monocular.MonocularCamera;
import edu.wpi.team190.gompeilib.io.camera.monocular.config.CameraMount;
import edu.wpi.team190.gompeilib.io.camera.monocular.config.CameraPipeline;
import edu.wpi.team190.gompeilib.io.camera.monocular.config.MonocularCameraConfig;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.MonocularCameraObservations;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.PipelineType;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.mockito.MockedStatic;
import org.wpilib.fields.Field;
import org.wpilib.fields.FieldTag;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;

public class LimelightFieldMapTest extends GompeiLibTestBase {
  @Test
  public void testPublishSharesTheDeployedMapWithEveryLimelight() {
    FieldMap map = mock(FieldMap.class);
    try (MockedStatic<FieldMap> maps = mockStatic(FieldMap.class);
        MockedStatic<Limelight> limelights = mockStatic(Limelight.class)) {
      maps.when(() -> FieldMap.fromDeployDirectory("fields/2027.fmap")).thenReturn(map);

      LimelightFieldMap.publish("fields/2027.fmap");

      limelights.verify(() -> Limelight.setSharedMap(map));
    }
  }

  @Test
  public void testClearRemovesTheSharedMap() {
    try (MockedStatic<Limelight> limelights = mockStatic(Limelight.class)) {
      LimelightFieldMap.clear();
      limelights.verify(Limelight::clearSharedMap);
    }
  }

  private static final double LENGTH = 16.0;
  private static final double WIDTH = 8.0;

  /** One tag at field center, 0.5 m up, facing the blue wall, in WPILib's blue-origin frame */
  private static Field field() {
    return new Field(
        "test",
        "2027",
        "test",
        null,
        LENGTH,
        WIDTH,
        "FRC",
        List.of(
            new FieldTag(
                1, new Pose3d(LENGTH / 2, WIDTH / 2, 0.5, new Rotation3d(0, 0, Math.PI)))));
  }

  @Test
  public void testWritesTagsRelativeToTheFieldCenter() {
    String contents = LimelightFieldMap.fromField(field(), Millimeters.of(165.1)).getContents();

    assertTrue(contents.contains("\"fieldlength\":16.000000000"), contents);
    assertTrue(contents.contains("\"fieldwidth\":8.000000000"), contents);
    assertTrue(contents.contains("\"id\":1"), contents);
    assertTrue(contents.contains("\"family\":\"apriltag3_36h11_classic\""), contents);
    assertTrue(contents.contains("\"size\":165.100000000"), contents);
    // Facing -X: the rotation is a half turn about Z, and the tag sits at the center, 0.5 m up
    String transform = contents.substring(contents.indexOf("\"transform\":[") + 13);
    double[] values =
        List.of(transform.substring(0, transform.indexOf(']')).split(",")).stream()
            .mapToDouble(Double::parseDouble)
            .toArray();
    assertArrayEquals(
        new double[] {-1, 0, 0, 0, 0, -1, 0, 0, 0, 0, 1, 0.5, 0, 0, 0, 1}, values, 1e-9);
  }

  @Test
  public void testSeparatesEveryTag() {
    Field field =
        new Field(
            "test",
            "2027",
            "test",
            null,
            LENGTH,
            WIDTH,
            "FRC",
            List.of(
                new FieldTag(1, new Pose3d(1, 1, 0.5, Rotation3d.ZERO)),
                new FieldTag(2, new Pose3d(2, 2, 0.5, Rotation3d.ZERO))));
    String contents = LimelightFieldMap.fromField(field).getContents();

    assertTrue(contents.contains("0,0,0,1]},{\"id\":2,"), contents);
    assertTrue(contents.contains("{\"id\":1,"), contents);
    assertTrue(contents.endsWith("0,0,0,1]}]}"), contents);
  }

  @Test
  public void testTheSimulatorSeesTheFieldsTags() {
    FieldMap map = LimelightFieldMap.fromField(field());
    // The robot sits 3 m from the tag, facing it
    Pose3d robotPose = new Pose3d(LENGTH / 2 - 3, WIDTH / 2, 0, Rotation3d.ZERO);
    MonocularCameraConfig config =
        MonocularCameraConfig.builder()
            .withName("limelight-fieldmap")
            .withMount(new CameraMount.Fixed(new Pose3d(0, 0, 0.5, Rotation3d.ZERO)))
            .withPipelines(List.of(new CameraPipeline.Stored("tags", 0, PipelineType.FIDUCIAL)))
            .build();
    MonocularCamera camera =
        new MonocularCamera(
            config,
            c -> {
              MonocularCameraIOLimelightSim sim =
                  new MonocularCameraIOLimelightSim(
                      c,
                      LimelightModel.LIMELIGHT_4,
                      LimelightHardware.LIMELIGHT_4,
                      map,
                      () -> robotPose);
              sim.getSim().withSeed(190).withPixelNoise(0);
              return sim;
            });
    camera.periodic("Vision/limelight-fieldmap");
    MonocularCameraObservations observations = camera.getObservations();

    assertEquals(1, observations.fiducials().length, "fiducials");
    assertEquals(1, observations.fiducials()[0].tagId());
    assertEquals(3.0, observations.fiducials()[0].distanceMeters(), 0.05);
  }
}
