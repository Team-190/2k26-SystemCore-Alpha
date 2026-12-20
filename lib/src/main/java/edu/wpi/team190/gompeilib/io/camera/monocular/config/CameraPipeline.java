package edu.wpi.team190.gompeilib.io.camera.monocular.config;

import edu.wpi.team190.gompeilib.io.camera.monocular.inputs.PipelineType;
import java.util.Objects;

/**
 * A pipeline a camera can run. Each camera's pipelines have distinct names and distinct indices, so
 * every frame can be traced to the pipeline that produced it.
 */
public sealed interface CameraPipeline {
  /**
   * Gets the name subsystems select this pipeline by.
   *
   * @return the name
   */
  String name();

  /**
   * Gets the device slot the pipeline runs in.
   *
   * @return the index
   */
  int index();

  /**
   * Gets what the pipeline looks for.
   *
   * @return the type
   */
  PipelineType type();

  /**
   * A pipeline configured on the device, such as in its web interface, and selected by index.
   *
   * @param name the name subsystems select it by
   * @param index the device slot it is stored in
   * @param type what it looks for
   */
  record Stored(String name, int index, PipelineType type) implements CameraPipeline {
    /** Checks the fields. */
    public Stored {
      Objects.requireNonNull(name, "name");
      Objects.requireNonNull(type, "type");
      if (index < 0) {
        throw new IllegalArgumentException("Pipeline index must be at least 0, got " + index);
      }
    }
  }

  /**
   * A pipeline the robot deploys to the device, which runs it in place of what is stored in its
   * slot. Built by a vendor factory that reads the deploy file, such as {@code
   * LimelightPipelines.deployed}.
   *
   * @param name the name subsystems select it by
   * @param index the device slot it runs in
   * @param type what it looks for, read from the file
   * @param deployPath the file, relative to the robot's deploy directory
   * @param contents the file's contents, in the device's own format
   */
  record Deployed(String name, int index, PipelineType type, String deployPath, String contents)
      implements CameraPipeline {
    /** Checks the fields. */
    public Deployed {
      Objects.requireNonNull(name, "name");
      Objects.requireNonNull(type, "type");
      Objects.requireNonNull(deployPath, "deployPath");
      Objects.requireNonNull(contents, "contents");
      if (index < 0) {
        throw new IllegalArgumentException("Pipeline index must be at least 0, got " + index);
      }
    }
  }
}
