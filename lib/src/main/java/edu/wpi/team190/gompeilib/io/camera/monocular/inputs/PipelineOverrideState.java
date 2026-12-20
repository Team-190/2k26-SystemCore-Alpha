package edu.wpi.team190.gompeilib.io.camera.monocular.inputs;

/** The state of a pipeline the robot deployed to the camera. */
public enum PipelineOverrideState {
  /** The camera cannot run robot-deployed pipelines */
  NOT_SUPPORTED,

  /** No deployed pipeline is requested */
  OFF,

  /** The deployed pipeline is running */
  ACTIVE,

  /** The camera's web interface turned the deployed pipeline off */
  FORCED_OFF,

  /** A deployed pipeline is enabled but none was received */
  NO_CONFIGURATION,

  /** The deployed pipeline failed to parse or was too large */
  PARSE_ERROR,

  /** The camera reported a state this library does not know */
  UNKNOWN
}
