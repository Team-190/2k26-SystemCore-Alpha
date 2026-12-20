package edu.wpi.team190.gompeilib.io.camera.monocular.limelight;

import com.limelightvision.PipelineConfiguration;
import edu.wpi.team190.gompeilib.io.camera.monocular.config.CameraPipeline;
import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.PipelineType;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/** Builds Limelight pipelines that the robot deploys, from {@code .vpr} files. */
public final class LimelightPipelines {
  /** Limelight's key for a pipeline's type in a {@code .vpr} file */
  private static final Pattern PIPELINE_TYPE =
      Pattern.compile("\"pipeline_type\"\\s*:\\s*\"([^\"]*)\"");

  /** The type Limelight assumes when a {@code .vpr} file names none */
  private static final String DEFAULT_PIPELINE_TYPE = "pipe_color";

  private LimelightPipelines() {}

  /**
   * Loads a pipeline from a {@code .vpr} file exported from the Limelight web interface. Its type
   * comes from the file. Fails at construction, not on the field, if the file is missing, empty or
   * over Limelight's size limit.
   *
   * @param name the name subsystems select it by
   * @param index the slot it runs in on the camera; deployed pipelines replace that slot's contents
   * @param deployPath the file, relative to the robot's deploy directory ({@code .vpr} is optional)
   * @return the pipeline
   * @throws IllegalArgumentException if the file is empty or larger than {@link
   *     com.limelightvision.Limelight#MAX_PIPELINE_CONFIGURATION_OVERRIDE_BYTES}
   * @throws java.io.UncheckedIOException if the file cannot be read
   */
  public static CameraPipeline.Deployed deployed(String name, int index, String deployPath) {
    PipelineConfiguration configuration = PipelineConfiguration.fromDeployDirectory(deployPath);
    return fromConfiguration(name, index, deployPath, configuration);
  }

  /**
   * Builds a deployed pipeline from {@code .vpr} contents already in memory.
   *
   * @param name the name subsystems select it by
   * @param index the slot it runs in on the camera
   * @param deployPath where the contents came from, for logs and errors
   * @param contents the {@code .vpr} contents
   * @return the pipeline
   * @throws IllegalArgumentException if the contents are empty or too large
   */
  public static CameraPipeline.Deployed fromContents(
      String name, int index, String deployPath, String contents) {
    return fromConfiguration(name, index, deployPath, PipelineConfiguration.fromString(contents));
  }

  private static CameraPipeline.Deployed fromConfiguration(
      String name, int index, String deployPath, PipelineConfiguration configuration) {
    String contents = configuration.getContents();
    return new CameraPipeline.Deployed(name, index, typeOf(contents), deployPath, contents);
  }

  /**
   * Reads a {@code .vpr} file's pipeline type.
   *
   * @param contents the {@code .vpr} contents
   * @return the pipeline type
   */
  static PipelineType typeOf(String contents) {
    Matcher matcher = PIPELINE_TYPE.matcher(contents);
    return LimelightConversions.toPipelineType(
        matcher.find() ? matcher.group(1) : DEFAULT_PIPELINE_TYPE);
  }
}
