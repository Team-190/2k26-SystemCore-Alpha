package edu.wpi.team190.gompeilib.io.camera.monocular.outputs;

/** How a camera drives its illumination LEDs. */
public enum CameraLEDMode {
  /** The active pipeline decides */
  PIPELINE_CONTROL,

  /** Off */
  OFF,

  /** Blinking */
  BLINK,

  /** On */
  ON
}
