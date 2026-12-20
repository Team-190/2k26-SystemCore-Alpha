package edu.wpi.team190.gompeilib.io.camera.monocular.inputs;

/** The state of a field map the robot deployed to its cameras. */
public enum SharedFieldMapState {
  /** The camera cannot use a robot-deployed field map */
  NOT_SUPPORTED,

  /** No field map is deployed */
  OFF,

  /** The deployed field map is in use */
  ACTIVE,

  /** The deployed field map failed to parse or was too large */
  PARSE_ERROR,

  /** The camera reported a state this library does not know */
  UNKNOWN
}
